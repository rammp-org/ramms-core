// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Curb/RammsCurbPlanner.h"
#include "Curb/RammsCurbSchedule.h"
#include "Tasks/Task.h"

/**
 * A per-wheel plan made off the game thread. A plan takes tens to a few
 * hundred milliseconds (the plan lines say how long), too long for a tick, so
 * a re-plan -- the terrain refined on the approach, the robot slowed or
 * nudged -- runs as a UE::Tasks task on a copy of its input; the game thread
 * polls for it and swaps the schedule in when it is done. Not reflected, not
 * exported.
 */
namespace RammsCurb
{
	class FPlanTask
	{
	public:
		FPlanTask() = default;
		~FPlanTask();

		FPlanTask(const FPlanTask&) = delete;
		FPlanTask& operator=(const FPlanTask&) = delete;

		/** Plan a copy of In on a task: in the background, or, with
		 *  Ramms.Curb.PlanInStep 1, waited for here (the caller held until it is
		 *  done, so IsReady() is true on return). A plan already under way is
		 *  left to finish and its result dropped: only the latest counts. */
		void Launch(const FPlannerInput& In);

		/** Launched and not yet taken (running or done). */
		bool IsPending() const { return bPending; }

		/** Done and not yet taken. */
		bool IsReady() const;

		/** The finished schedule (moved out); false while it is still running or
		 *  nothing is pending. */
		bool Take(FCurbSchedule& Out);

		/** Block until the pending plan is done (tests; shutdown). */
		void Wait() const;

		/** A plan already made, pending and done as if launched and planned here
		 *  (tests: the controller's take of a plan it did not have to make). */
		void PutDone(FCurbSchedule Made);

		/** Seconds from launch to now (or to when it was taken). */
		double PendingSeconds() const;

		/** How long Launch held the caller for the copy and the hand-off (s).
		 *  Not the wait under Ramms.Curb.PlanInStep: PendingSeconds has that. */
		double LaunchSeconds() const { return LastLaunchSeconds; }

	private:
		UE::Tasks::TTask<FCurbSchedule> Task;
		bool							bPending = false;
		double							LaunchedAt = 0.0;
		double							TakenAt = 0.0;
		double							LastLaunchSeconds = 0.0;
	};
} // namespace RammsCurb
