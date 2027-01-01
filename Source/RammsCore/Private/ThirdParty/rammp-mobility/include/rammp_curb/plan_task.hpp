#pragma once

#include <atomic>
#include <memory>
#include <vector>

#include "rammp_curb/curb_planner.hpp"
#include "rammp_curb/planner.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/workers.hpp"

/**
 * A plan made in the background, by any planner. One takes tens to a few hundred milliseconds (the
 * plan lines say how long), too long for a tick, so a re-plan -- the terrain refined on the
 * approach, the robot slowed or nudged -- runs on the program's Workers on a copy of its input; the
 * control loop polls for it and swaps the schedule in when it is done.
 *
 * In the background only where the program has given Workers that have one (rammp::Workers::use, as
 * with rammp::Threads). In a program that has given none, the plan is made on the control loop's
 * own thread by the first is_ready(), which it holds up for as long as the plan takes.
 */
namespace rammp::curb {

class PlanTask {
public:
  PlanTask() = default;
  /** A plan under way is given up, and waited for until it has stopped; one that nobody has begun is
   *  dropped. */
  ~PlanTask();

  PlanTask(const PlanTask &) = delete;
  PlanTask &operator=(const PlanTask &) = delete;

  /**
   * Plan a copy of In on a task: in the background, or, with Curb.PlanInStep 1, waited for here
   * (the caller held until it is done, so is_ready() is true on return). A plan already under way
   * is given up (PlannerInput::given_up): only the latest counts; one not yet begun is not
   * made. planner makes it, and is to live as long as this does, or until a wait() after its last
   * launch.
   */
  void launch(const PlannerInput &in, const CurbPlanner &planner = per_wheel_planner());

  /** Launched and not yet taken (running or done). */
  bool is_pending() const { return pending_; }

  /** Done and not yet taken. (Without Workers of the program's: made here.) */
  bool is_ready() const;

  /** The finished schedule (moved out); false while it is still running or nothing is pending. */
  bool take(CurbSchedule &out);

  /** Wait until the pending plan is done, and any before it that is still made (tests; shutdown). */
  void wait() const;

  /**
   * A plan already made, pending and done as if launched and planned here
   * (tests: the controller's take of a plan it did not have to make).
   */
  void put_done(CurbSchedule made);

  /** Seconds from launch to now (or to when it was taken). */
  double pending_seconds() const;

  /**
   * How long Launch held the caller for the copy and the hand-off (s).
   * Not the wait under Curb.PlanInStep: pending_seconds has that.
   */
  double launch_seconds() const { return last_launch_seconds_; }

  /**
   * How long Launch held the caller for the plan itself, with Curb.PlanInStep 1 (s); 0: it did not.
   * Worth a line in the log: left on by mistake, the robot rolls on with nothing ticking meanwhile.
   */
  double held_seconds() const { return last_held_seconds_; }

private:
  /** A plan asked for, and how far it is. */
  struct Making {
    enum State { ASKED, BEGUN, MADE, DROPPED };
    rammp::Task<CurbSchedule> task;
    std::shared_ptr<std::atomic<State>> state;
  };
  /** No more wanted: not begun, where it can still be kept from it; else told to stop. */
  void leave_task();

  rammp::Task<CurbSchedule> task_;
  std::shared_ptr<std::atomic<Making::State>> state_;
  /** What the plan under way looks at to see that it is no longer wanted. */
  std::shared_ptr<std::atomic<bool>> given_up_;
  /** Those before it that were begun, and may not be done. */
  std::vector<Making> left_;
  bool pending_ = false;
  double launched_at_ = 0.0;
  double taken_at_ = 0.0;
  double last_launch_seconds_ = 0.0;
  double last_held_seconds_ = 0.0;
};

} // namespace rammp::curb
