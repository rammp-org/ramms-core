// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsControlTypes.h"
#include "RammsRobotStop.h"

// The robot base's two stop latches as plain state (no engine object): what
// each event does, what a reset and a pending restore wait for, when a robot
// counts as at rest, and the words the status line says. The base carries the
// actions out (URammsRobotBaseComponent).

namespace RammsStop
{
	/** What an event asks the robot base to carry out, once. */
	enum class EAction : uint8
	{
		None,
		/** Stop the motors as an emergency stop does and tell the controllers. */
		ApplyEStop,
		/** Stop the motors as a power loss does, forget, and tell the controllers. */
		ApplyPowerLoss,
		/** Leave an emergency stop: lift it, the wheel brakes left closed; the controllers go on. */
		LeaveWarm,
		/** Power back, no emergency stop: the controllers start cold, then go on. */
		LeaveCold,
		/** Power back under an emergency stop: the controllers start cold; the motors go from switched off to held. */
		LeaveColdStillEStopped
	};

	/** What leaving a stop waits for, as the base finds it. */
	struct FLeaveConditions
	{
		/** No motion input off centre: on the control surface for the quiet time, and on no controller's own path. */
		bool bInputsCentred = true;
		/** Which input is held, for the words ("drive.forward (Gamepad)"). */
		FString InputHeld;
		/** The robot has been at rest for the rest time. */
		bool bAtRest = true;
		/** It has not, for so long that its brakes are taken to slip: rest is not waited for. */
		bool bSlipWaived = false;
		/** How it still moves, for the words ("12 cm/s"). */
		FString Moving;
	};

	/** The two latches. */
	struct FLatch
	{
		bool bEStop = false;
		bool bPowerLost = false;
		/** Power was asked back; it comes back on the first step the conditions are met. */
		bool bRestoreAsked = false;

		ERammsStopState State() const
		{
			return bPowerLost ? (bEStop ? ERammsStopState::PowerLostEmergencyStop : ERammsStopState::PowerLost)
							  : (bEStop ? ERammsStopState::EmergencyStop : ERammsStopState::Running);
		}
		bool IsActive() const { return bEStop || bPowerLost; }

		/** The emergency stop: never refused. Already set: nothing. With no power: the latch is set and nothing
		 *  else changes. */
		EAction TriggerEStop();
		/** Power lost. Already lost: nothing but a pending restore forgotten. */
		EAction LosePower();
		/** Reset the emergency stop. None with OutRefusal filled: refused, and nothing has changed. None with
		 *  OutRefusal empty: there was none to reset. */
		EAction Reset(const FLeaveConditions& Conditions, FString& OutRefusal);
		/** Ask for power back: always accepted (no power lost: nothing to do). */
		void AskRestore();
		/** Every step while a restore is asked: the action once the conditions are met, else None with what it
		 *  waits for. */
		EAction StepRestore(const FLeaveConditions& Conditions, FString& OutWaiting);
		/** A simulation reset: both latches off. True if either was set. */
		bool Clear();
	};

	/** Why a stop cannot be left yet (empty: it can). bReset: an emergency stop's reset, which also needs power. */
	FString WhyNotLeave(const FLatch& Latch, const FLeaveConditions& Conditions, bool bReset);

	/**
	 * Values' travel over a window, as a rate: how far the one that went furthest moved in the last WindowSeconds,
	 * over the time that spans. A joint that trembles about one place (a held joint under a load that rocks, a pose
	 * read with noise) reads near nothing, where its rate from one sample to the next does not; one that travels
	 * reads its mean rate. While less than a window has gone by it reads over what has: high, never low.
	 */
	struct FJointTravel
	{
		void Reset() { History.Reset(); }
		/** One sample of every value, on the clock the rest watch goes by; the largest travel so far, as a rate. */
		double Sample(double Time, TConstArrayView<float> Values, double WindowSeconds);
		/** After Sample: how far each value ranged over what is kept. */
		void GetRanges(TArray<float, TInlineAllocator<16>>& OutRanges) const;
		/** After Sample: the time what is kept spans (s): a window, or a sample more, once that much has gone by. */
		double GetSpan() const { return History.Num() > 1 ? History.Last().Time - History[0].Time : 0.0; }

	private:
		struct FEntry
		{
			double								Time = 0.0;
			TArray<float, TInlineAllocator<16>> Values;
		};
		TArray<FEntry> History;
	};

	/** Whether a robot has come to rest, from its chassis' place and heading and its fastest joint, sampled on
	 *  one clock. */
	struct FRestWatch
	{
		/** Begin watching (a stop begins): not at rest until shown. */
		void Reset(double Time);
		/** One sample: the chassis' place (cm), heading (deg) and the fastest position actuator's rate now. A clock gone
		 *  back since the last sample (a simulation reset) begins the watch again from this one. */
		void Sample(double Time, const FVector& Place, double YawDeg, double JointRate, const FRammsStopSettings& Settings);
		/** At rest over the last Settings.ResetRestSeconds: in that time the chassis moved and turned, and the
		 *  position actuators travelled, less than their rates allow. Not before that much time has been watched. */
		bool IsAtRest(const FRammsStopSettings& Settings) const;
		/** Not at rest for Settings.SlipResetSeconds since it began or last was: its brakes are taken to slip. */
		bool IsSlipping(const FRammsStopSettings& Settings) const;
		/** At rest at the last sample (for however short). */
		bool IsStill() const { return bStill; }

		double SpeedCmS = 0.0;
		double YawRateDegS = 0.0;
		double JointRate = 0.0;

	private:
		bool   bHasSample = false;
		bool   bStill = false;
		double LastTime = 0.0;
		/** The chassis' place and heading as travel from the first sample (cm; deg, unwound), over the rest time. */
		FVector		 Origin = FVector::ZeroVector;
		double		 LastYaw = 0.0;
		double		 Turned = 0.0;
		FJointTravel Chassis;
		double		 Span = 0.0;
		/** Since when it has been still (valid while bStill), and since when it has not. */
		double StillSince = 0.0;
		double MovingSince = 0.0;
	};

	/**
	 * Whether what a stop holds is holding, read from the robot as it is, from the moment a latch is set: the chassis
	 * on its braked wheels, and each position actuator whose brake can slip. Not holding is said as soon as it shows,
	 * and a joint that has given way stays said for as long as the latch stands (one that falls to its end stop moves
	 * no more, and has still not held). The figures, from what the simulator showed (stop_fixes.md):
	 *  - the chassis slides when, from SlideAfterSeconds on, its speed over each of the last two quarter-seconds is
	 *    over SlideCmS, neither slows on the one before by more than SlowingCmS (a deceleration of 20 cm/s^2: it is
	 *    not braking down), and it goes onward -- the way it went as the stop began, or downhill. Said once it has
	 *    been so for a fifth of a second. (Braking from speed slows it by tens of cm/s a quarter-second; after a stop
	 *    a robot rocks back on its springs, or its other wheels come down, against the way it went and uphill: Gen1
	 *    stopped heading down 12 deg came back 7.6 cm at up to 14 cm/s. Every stop of the re-check's matrix replayed:
	 *    no slide said; with a brake too weak or none, said 0.76 to 0.81 s after the stop.)
	 *  - a judged position actuator (SetJudged: one whose stop brake can slip -- a rated friction brake, or none) gives
	 *    way when, from SettleSeconds on, it went more than MovingGiveWay in the last quarter-second (it moves at over
	 *    MovingGiveWay / 0.25 a second) or stands more than SettledGiveWay from where it was at SettleSeconds -- or,
	 *    before that, more than EarlyGiveWay from where it was at the latch. (A joint pinned where it stands or held
	 *    under power does not slip: the springs of a sprung one swing it by over a centimetre in a hard stop and back,
	 *    and one moving fast as the stop latches runs on by what it covers in the frame before the stop reaches the
	 *    physics -- a translator at 13 cm/s ran on 0.96 cm frame-locked -- which is not giving way, so they are not
	 *    judged. A judged one that holds runs on by that frame and its brake's stop: a few hundredths at most. Joints
	 *    that had no brake, or one too weak for their load, fell by 0.18 to 1.9 rad within a second or so.)
	 *    Each in its own units (SetLinear): a hinge's figures are rad, a slide's cm (EarlyGiveWayCm ...): a slide is
	 *    not judged 57 times tighter than a hinge.
	 */
	struct FHoldWatch
	{
		static constexpr double Quarter = 0.25;
		static constexpr double SlideAfterSeconds = 0.5;
		static constexpr double SlideCmS = 3.0;
		static constexpr double SlowingCmS = 5.0;
		static constexpr double SettleSeconds = 0.3;
		static constexpr double EarlyGiveWay = 0.3;
		static constexpr double MovingGiveWay = 0.1;
		static constexpr double SettledGiveWay = 0.25;
		/** A slide's (cm): over what Gen1's translators, sprung on their servos and held through a hard stop, swing by
		 *  and come back from (stop_review_fixes.md); a slide that falls goes on past them. */
		static constexpr double EarlyGiveWayCm = 3.0;
		static constexpr double MovingGiveWayCm = 1.0;
		static constexpr double SettledGiveWayCm = 2.5;

		/** A latch is set at Time: the watch starts over. */
		void Reset(double Time);
		/** One sample: the chassis' place (cm) and every watched actuator's value, in one order throughout. */
		void Sample(double Time, const FVector& Place, TConstArrayView<float> Values);
		/** Which actuators (in the order sampled) are judged for giving way; none given: all. */
		void SetJudged(TConstArrayView<bool> InJudged) { Judged = TArray<bool, TInlineAllocator<16>>(InJudged); }
		/** Which actuators (in the order sampled) are slides, their values in cm; none given: every one a hinge (rad). */
		void SetLinear(TConstArrayView<bool> InLinear) { Linear = TArray<bool, TInlineAllocator<16>>(InLinear); }

		/** The chassis' speed over the last quarter-second (cm/s), and whether it is lower than over the one before. */
		double SpeedCmS = 0.0;
		bool   bSlowing = false;
		/** Sliding on its braked wheels (above), and gaining speed as it does. */
		bool bSliding = false;
		bool bGaining = false;
		/** How far the chassis has gone since the latch (cm, straight). */
		double GoneCm = 0.0;
		/** Per actuator (the order sampled): it has given way since the latch, and how far it stands from where it was
		 *  at the latch. */
		TArray<bool, TInlineAllocator<16>>	GaveWay;
		TArray<float, TInlineAllocator<16>> FromLatch;

	private:
		struct FEntry
		{
			double								Time = 0.0;
			FVector								Place = FVector::ZeroVector;
			TArray<float, TInlineAllocator<16>> Values;
		};
		/** The samples of the last three quarter-seconds, and one before. */
		TArray<FEntry>						History;
		double								Start = 0.0;
		bool								bHasStart = false;
		FVector								StartPlace = FVector::ZeroVector;
		TArray<float, TInlineAllocator<16>> AtLatch;
		TArray<float, TInlineAllocator<16>> AtSettle;
		bool								bSettleTaken = false;
		/** Since when the chassis has not been braking down (negative: it is). */
		double SlideSince = -1.0;
		/** The way it went as the stop began (unit; zero: it stood). */
		FVector							   TravelDir = FVector::ZeroVector;
		bool							   bTravelTaken = false;
		TArray<bool, TInlineAllocator<16>> Judged;
		TArray<bool, TInlineAllocator<16>> Linear;
		/** The latest sample at or before Time (the first one kept, where none is). */
		const FEntry& At(double Time) const;
	};

	/** What the status line reads from. */
	struct FStatus
	{
		ERammsStopState State = ERammsStopState::Running;
		bool			bRestoreAsked = false;
		/** At rest now; its brakes taken to slip; how fast (cm/s). */
		bool   bStill = true;
		bool   bSlipping = false;
		bool   bSlipWaived = false;
		double SpeedCmS = 0.0;
		/** Its speed is falling (braking), not rising or steady. */
		bool bSlowing = true;
		/** Sliding on its braked wheels (FHoldWatch), gaining speed as it does; how far it went since the stop (cm). */
		bool   bSliding = false;
		bool   bGaining = false;
		double GoneCm = 0.0;
		/** The actuators that have given way under the stop, in words ("seat_tilt moved 0.42"). */
		FString GaveWay;
		/** Wheels and actuators the stop leaves without a brake, as they are authored (FRammsMotorSpec::bHasPowerLossBrake
		 *  false): free. */
		FString NoBrake;
		/** Wheels that bore the robot as it stopped and bear nothing now that it is at rest: it rests tipped off them. */
		FString Tipped;
		/** A motion input is held off centre (and which). */
		bool	bInputHeld = false;
		FString InputHeld;
		/** A note still to be read (a refusal, "reset", "power restored"), and whether it is a refusal. */
		FString Note;
		bool	bNoteIsRefusal = false;
		/** What a pending restore waits for. */
		FString Waiting;
		/** The wheels' stop brakes are still closed (after a reset or restore, until driven). */
		bool bBrakesLinger = false;
		/** Wheels the stop could not brake (their names): unpowered and free. */
		FString Unbraked;
		/** The robot waits for a drive mode to be selected (stopped out of its stance). */
		bool bStancePending = false;
		/** The emergency stop / the power loss was set by a person at the robot's own controls: undone only there. */
		bool bEStopAtControls = false;
		bool bPowerLossAtControls = false;
		/** A simulation reset kept the stop: the robot is back at its start, still stopped. */
		bool bKeptThroughReset = false;
	};
	FString StatusLine(const FStatus& Status, ERammsControlTextSeverity& OutSeverity);
} // namespace RammsStop
