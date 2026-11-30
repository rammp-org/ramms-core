// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "RammsRobotStop.generated.h"

// A robot's two stops beyond the stick let go, both latched on its robot base
// (URammsRobotBaseComponent):
//
//  - the EMERGENCY STOP: every drive command is ignored, the wheels are stopped
//    by their brakes at the e-stop value (they may lock and slide), every other
//    actuator is held under power where it is, every controller ends what it
//    was doing. Nothing moves until a deliberate reset, which is refused while
//    a motion input is off centre or the robot still moves;
//  - a simulated POWER LOSS: the wheel brakes close as in an emergency stop
//    and the wheels' motors give no torque; every other actuator is held by
//    its own power-off brake where its joint stands as the brake closes (not
//    where it was commanded), and the controllers forget what they were
//    doing. Power restored, they start cold, as at spawn, and move nothing by
//    themselves. (A backend may model a brake that does not slip as the
//    actuator's own servo pinned where the joint stands: the actuator's
//    force then reads as the brake's holding force, not zero.)
//
// The two are independent: either may be set during the other; with both set
// the motors are in the power-loss condition, and power back leaves the robot
// in its emergency stop.

/** Where a robot's two stop latches stand. (The order is the safety.state control's.) */
UENUM(BlueprintType)
enum class ERammsStopState : uint8
{
	/** Neither latch set. */
	Running,
	/** The emergency stop is latched: reset to go on. */
	EmergencyStop UMETA(DisplayName = "E-stop"),
	/** Power is lost: restore it. */
	PowerLost,
	/** Both: restore power, then reset. */
	PowerLostEmergencyStop UMETA(DisplayName = "Power lost, e-stop set")
};

/** Which of the two a controller is told of (IRammsStopParticipant::OnRobotStopped). */
UENUM(BlueprintType)
enum class ERammsStopCause : uint8
{
	EmergencyStop,
	PowerLoss
};

/** A robot's stop settings: every assumption the two stops make that is not a motor's own (those are on its
 *  registry row: FRammsMotorSpec::bHasPowerLossBrake, EStopBrakeTorque, BrakeTorque). */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FRammsStopSettings
{
	GENERATED_BODY()

	/** The power-loss brake of a position actuator whose row gives no figure (BrakeTorque 0), N.m about its joint
	 *  (N on a slide). 0: it does not slip. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float UnratedActuatorBrakeTorque = 0.0f;

	/** Actuators of the robot that have no registry row (an arm's joints, a gripper) and no power-loss brake: a
	 *  power loss leaves them free. By the backend's own name for the actuator. Every other such actuator is taken
	 *  to have a brake that does not slip. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop")
	TArray<FName> ActuatorsWithoutPowerLossBrake;

	/** A stop is left (an emergency stop reset, a power restore completed) only once no motion input has been
	 *  commanded off centre for this long (s, real time), and not in the last three frames either. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float ResetQuietSeconds = 0.3f;

	/** ...and once the robot has been at rest for this long (s, on the physics clock where there is one): its
	 *  chassis under ResetRestSpeedCmS and ResetRestYawDegS, every position actuator under ResetRestJointRate
	 *  (rad/s; cm/s on a slide). Each is read as how far it went over this long, not as a rate from one sample to
	 *  the next: a held joint that trembles where it stands, or a pose read with a little noise, is at rest. (One
	 *  figure for hinges and slides: a slide held by a spring settles by a few hundredths of a centimetre for as
	 *  long as it stands, which is at rest too.) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float ResetRestSeconds = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float ResetRestSpeedCmS = 2.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float ResetRestYawDegS = 2.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float ResetRestJointRate = 0.2f;

	/** A robot that has not come to rest this long (s) after a stop, its brakes slipping on the slope, may be
	 *  reset all the same, so that its drive's own hold can take it. 0: a reset always waits for rest. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float SlipResetSeconds = 5.0f;

	/** A simulation reset (the physics clock running backwards) clears both latches and lifts the stop: the robot
	 *  is back at its start and every controller starts over, as after a respawn. Not a latch a person set at the
	 *  robot's own controls, whoever asked for the reset: that stays, every actuator held afresh where it stands at
	 *  the start (as every latch does with this off). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop")
	bool bClearOnSimulationReset = true;

	/** How long (s) the status line keeps a note of what just happened (a reset, a restore, a refusal). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stop", meta = (ClampMin = "0.0"))
	float StatusNoteSeconds = 5.0f;
};

UINTERFACE(MinimalAPI)
class URammsStopParticipant : public UInterface
{
	GENERATED_BODY()
};

/**
 * A controller that is told of its robot's stops, so that its own state is in order afterwards. The robot base
 * (URammsRobotBaseComponent) stops the motors itself and refuses every motor write while a stop is latched: a
 * controller that ignores these calls still cannot move anything. Gathered from the base's actor and the actors it
 * carries, each time a stop begins or ends, and called in GetStopOrder's order.
 */
class RAMMSCORE_API IRammsStopParticipant
{
	GENERATED_BODY()

public:
	/** A latch has just been set (each time one sets; not again for a trigger fired twice). The motors are
	 *  already stopped and the base refuses writes: end what you were doing, where it is. */
	virtual void OnRobotStopped(ERammsStopCause Cause) = 0;

	/** Power is back after a power loss: go cold, as at BeginPlay, and move nothing. The robot may still be in
	 *  its emergency stop (OnRobotStopCleared then follows its reset). */
	virtual void OnRobotPowerRestored() {}

	/** Neither latch is set any more: take up your stated state. */
	virtual void OnRobotStopCleared() {}

	/** True while an input this controller hears on a path that does not pass the control surface is off centre:
	 *  a stop is not left meanwhile. OutWhy: which, for the status line. */
	virtual bool IsStopClearBlocked(FString& OutWhy) const { return false; }

	/** Lower is told first. */
	virtual int32 GetStopOrder() const { return 0; }
};
