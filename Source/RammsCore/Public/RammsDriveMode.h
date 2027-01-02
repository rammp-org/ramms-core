// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "RammsDriveMotion.h"
#include "RammsDriveStance.h"

#include "RammsDriveMode.generated.h"

/** Ways a robot is driven, as the drive controls name them (IRammsDriveMode::HoldBack). */
enum class ERammsDriveWays : uint8
{
	None = 0,
	Forward = 1 << 0,
	TurnLeft = 1 << 1,
	TurnRight = 1 << 2,
	SlideLeft = 1 << 3,
	SlideRight = 1 << 4,
	Back = 1 << 5,
	Sides = TurnLeft | TurnRight | SlideLeft | SlideRight,
};
ENUM_CLASS_FLAGS(ERammsDriveWays)

UINTERFACE(MinimalAPI)
class URammsDriveMode : public UInterface
{
	GENERATED_BODY()
};

/**
 * One way of driving a base. A robot may carry several -- a differential drive
 * and a holonomic drive on the same chassis -- with exactly one active.
 *
 * They cannot all be live at once: they advertise the same control Ids
 * (drive.forward, drive.turn) and would claim the same motors, so the surface
 * would see duplicates and the motors would be written by two controllers in
 * the same frame. An inactive mode therefore offers none of the controls the
 * modes share, claims no motors and sends no commands.
 *
 * It may keep offering controls under Ids no other mode uses, so long as none
 * of them moves the robot without first selecting the mode. The curb mode's
 * curb.negotiate is one: firing it is how that mode is entered, because the
 * curb mode selected by hand, with no crossing to run, hands straight back.
 *
 * Switching is not only a software matter on this hardware. The lift-drive
 * raises its centre wheels clear of the ground on the 5-bar linkages to run
 * holonomic, and lowers them to run differential -- so a mode also has a stance
 * it needs the robot in. That is why a mode reports its own stance rather than
 * the selector guessing one.
 */
class RAMMSCORE_API IRammsDriveMode
{
	GENERATED_BODY()

public:
	/** Stable id for this mode, e.g. "differential" or "holonomic". */
	virtual FName GetDriveModeId() const = 0;

	/** Human-readable, for the mode control's display. */
	virtual FText GetDriveModeDisplayName() const = 0;

	virtual bool IsDriveModeActive() const = 0;

	/** Take over, or stand down. A mode standing down must stop writing motors
	 *  and stop advertising the controls modes share (see above); the surface
	 *  is rebuilt around it. */
	virtual void SetDriveModeActive(bool bActive) = 0;

	/**
	 * The pose this mode needs the robot standing in, and false when it does
	 * not care.
	 *
	 * Holonomic wants the centre wheels lifted clear; differential wants them
	 * down and carrying load, because they are the treaded tyres that have to
	 * overcome the omni wheels' friction. Which wheels touch depends on the
	 * whole leg -- the 5-bar endpoint height and the corner cranks together --
	 * so this is a stance rather than a single height. See FRammsDriveStance.
	 */
	virtual bool GetRequiredStance(FRammsDriveStance& OutStance) const
	{
		return false;
	}

	// --- Changing mode on the move ---------------------------------------------
	//
	// URammsDriveModeSelector switches modes while the robot moves: the mode
	// coming in is handed the motion the robot has and carries on with it, and
	// the stance changes on a ramp rather than a jump. When the incoming mode
	// cannot carry part of that motion -- a differential drive cannot move its
	// drive axle sideways -- the outgoing one first brings that part to zero.
	// While the stance changes, the mode in charge is held to what the wheels
	// still on the ground carry, and kept still while its own are still going
	// down. All of these have defaults, so a mode that takes no part (it
	// drives nothing, or it runs its own speed control) need not implement any.

	/**
	 * The part of a motion this mode's kinematics can carry: Motion itself
	 * when it can carry anything (the default). A differential drive returns
	 * it without its sideways speed and with its yaw rate within what it can
	 * turn. The selector compares the robot's measured motion with this before
	 * it hands over, and has the outgoing mode remove the difference first.
	 */
	virtual FRammsDriveMotion GetCarriableMotion(const FRammsDriveMotion& Motion) const
	{
		return Motion;
	}

	/**
	 * Drive on, but keep the motion within Other.GetCarriableMotion() -- reached
	 * at a bounded rate, never a step -- until EndHandOver; the operator's
	 * commands still apply to the part Other carries. The selector calls it on
	 * the active mode while some of the robot's weight is, or is about to be,
	 * on wheels Other drives: on the outgoing mode before it hands over (Other
	 * the incoming mode, whose wheels are going down), and on the incoming mode
	 * through the rest of the stance change (Other the outgoing mode, whose
	 * wheels are still coming up). False when this mode cannot (the default):
	 * as the outgoing mode, the selector then hands over at once and says so.
	 */
	virtual bool BeginHandOver(const IRammsDriveMode& Other)
	{
		return false;
	}

	/** The bound BeginHandOver set is over: the stance change is done, or the
	 *  switch refused (the mode stays active). Back to the operator's commands,
	 *  reached at the same bounded rate. (Stood down instead, a mode drops it
	 *  with everything else.) */
	virtual void EndHandOver() {}

	/**
	 * Called on the active mode while a stance change puts the wheels it
	 * drives down: with bHold true, drive nothing -- they are not on the ground
	 * yet, and a wheel spun in the air touches down spinning; with false, they
	 * are down. The selector holds an incoming mode this way through the first
	 * stage of a switch it makes at once (at rest). The default ignores it.
	 */
	virtual void HoldForStance(bool bHold) {}

	/**
	 * Called on a mode the selector has just stood down at rest while the
	 * incoming mode's wheels go down (the first stage of a change between two
	 * stances): with bHold true, keep the wheels this mode drives held still
	 * where they are -- they still carry the robot, which on a slope would
	 * otherwise roll -- driving nothing else and offering no controls; with
	 * false (the incoming mode's wheels are down), let them go as standing
	 * down does. Activated again meanwhile, the mode drops it. The default
	 * ignores it.
	 */
	virtual void HoldWheelsWhileInactive(bool bHold) {}

	/**
	 * Called on the incoming mode right after the selector activates it on the
	 * move: carry on from Motion, the robot's measured motion (within
	 * GetCarriableMotion), instead of starting from rest -- as where the mode
	 * starts, going from it to its operator's command at a bounded rate, not
	 * as a setpoint the operator cannot change. HoldSeconds is how long the
	 * stance change that follows takes, while the wheels this mode drives take
	 * the load: a mode whose command is not a speed (a torque-driven
	 * differential) may pull towards Motion for that long, while its operator
	 * keeps the stick where it was. With no command from the operator, go to
	 * rest from Motion as the mode would: speed carries across a switch, it
	 * does not keep a robot moving that nobody is driving. The default ignores
	 * it (the mode starts from rest, as before).
	 */
	virtual void SeedMotion(const FRammsDriveMotion& Motion, float HoldSeconds) {}

	// --- Holding still, and the base's attitude through a stance change ---------

	/**
	 * True when, with no command from its operator, this mode holds the robot
	 * still where it comes to rest -- on a slope too -- rather than letting its
	 * wheels roll free. A curb crossing hands the robot back at its end only
	 * to a mode that holds (URammsCurbNegotiationController). The default:
	 * false.
	 */
	virtual bool HoldsRobotStill() const
	{
		return false;
	}

	/**
	 * Called on the mode just activated by a hand-back from a mode that knows
	 * the ground under the robot (a curb crossing at its end): the ground's
	 * grade along the chassis' forward axis (deg, positive rising ahead) and,
	 * when known (above 0), the robot's mass (kg). A mode that holds the robot
	 * still takes the slope's pull up at once with it -- fed into the hold it
	 * begins within the next couple of seconds -- rather than finding it as
	 * the robot sags back down the slope. The default ignores it.
	 */
	virtual void SeedGroundSlope(float ForwardGradeDeg, float RobotMassKg) {}

	/**
	 * The least time (simulated seconds) a stance change away from this mode
	 * -- the selector's ramp from the pose it leaves the robot in to the next
	 * mode's stance -- should take, each stage, so that the base's attitude
	 * changes no faster than this mode allows; 0 (the default) asks nothing of
	 * it. A curb crossing that has just finished on a slope leaves the base
	 * level, and the next mode's stance follows the ground: the crossing asks
	 * that the base turn there no faster than its tilt limits
	 * (FRammsCurbTuning::TiltRateDegPerSec, TiltAccelDegPerSec2).
	 */
	virtual float GetStanceChangeMinSeconds() const
	{
		return 0.0f;
	}

	/**
	 * Motor targets this mode asks of the stance of the mode it is handing the
	 * robot to (IncomingModeId), for the switch the mode selector is asked for
	 * now (URammsDriveModeSelector::SetActiveMode, called with this mode
	 * active): each in place of that stance's own target for the same motor
	 * (keeping whether it is one of the stance's leads), and added to the
	 * stance where it names none (moved with the rest). Read once, as the
	 * switch is asked for; the stance itself is not changed. A curb crossing
	 * handing back puts the rider's seat back where the rider had it
	 * (FRammsCurbSeat::bRestoreRiderSeat). False (the default): nothing asked,
	 * the stance as it is.
	 */
	virtual bool GetHandOverStanceTargets(FName IncomingModeId, TArray<FRammsStanceMotorTarget>& OutTargets) const
	{
		return false;
	}

	// --- Being asked to go slower -------------------------------------------------

	/**
	 * A layer that is not driving asks this mode to go slower for a while: the
	 * level assist, while the ground turns under the robot faster than its
	 * legs can follow. Scale01 (0..1) is the share of the speed its operator
	 * asks for that the mode should give, forward and turn alike, so the path
	 * the operator steers is kept and only the pace along it changes. It is a
	 * request, not a command: it stands for HoldSeconds of simulated time and
	 * then lapses, so whoever makes it renews it every tick for as long as it
	 * holds, and a requester that stops (switched off, torn down, yielding to
	 * a crossing) leaves nothing behind. A mode with several requesters gives
	 * the least of the live requests; a new request from the same Requester
	 * replaces its last, and one with a scale of 1 or no HoldSeconds withdraws
	 * it.
	 *
	 * A request never stops the robot: a mode keeps a floor under the scale,
	 * and an operator holding the stick always moves. It is not a brake, and
	 * nothing to hold a robot still with. A mode that is not active takes no
	 * request, and a mode drops every request when it stands down or takes
	 * over. The default ignores it: a mode that runs its own speed (a curb
	 * crossing) is not slowed by anyone.
	 */
	virtual void SetDriveSpeedScale(FName Requester, float Scale01, float HoldSeconds) {}

	/**
	 * The speed over the ground this mode's operator is asking for now (cm/s,
	 * 0 or more), before any request to go slower (SetDriveSpeedScale): what
	 * the stick says, not what the robot is doing. For whoever asks the mode
	 * to go slower: a robot can be going faster than its stick asks (gravity,
	 * down the far side of a crest) or slower (a drive at its limit on a
	 * ramp), and a request sized by the speed there is, taken for the speed
	 * asked, chases the difference. Negative: this mode cannot say (the
	 * default; a mode whose stick asks a torque, not a speed).
	 */
	virtual float GetAskedSpeedCmS() const { return -1.0f; }

	// --- Being held back ------------------------------------------------------------

	/**
	 * A layer that is not driving keeps this mode from going some ways for a
	 * while: curb assist, short of a curb it does not cross. What the operator
	 * asks is driven but for those Ways; and going forward, or back, where that
	 * is one of them, the robot is first braked to rest as where its operator
	 * lets go, whatever the operator asks. The request stands for HoldSeconds of simulated time and then lapses,
	 * so whoever holds the robot renews it every tick; a new one from the same
	 * Requester replaces its last, and no Ways or no HoldSeconds withdraws it.
	 * A mode drops every one when it stands down or takes over, and one that
	 * is not active takes none. What the operator asks reads as it is given
	 * throughout. False when this mode does not take it (CanHoldBack).
	 */
	virtual bool HoldBack(FName Requester, ERammsDriveWays Ways, float HoldSeconds) { return false; }

	/** Whether this mode takes HoldBack as it stands now: active, and braked by something once nothing is asked of it. The
	 *  default: no. */
	virtual bool CanHoldBack() const { return false; }
};
