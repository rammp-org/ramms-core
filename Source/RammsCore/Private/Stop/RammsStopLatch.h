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
		/** One sample: the chassis' place (cm), heading (deg) and the fastest position actuator's rate now. */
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
	};
	FString StatusLine(const FStatus& Status, ERammsControlTextSeverity& OutSeverity);
} // namespace RammsStop
