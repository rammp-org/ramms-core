#pragma once

#include <string>
#include <vector>

#include "rammp_curb/planner.hpp"
#include "rammp_curb/schedule.hpp"

/**
 * Whether a plan of a crossing may be driven, whoever made it: a look at the plan alone against the
 * robot, the terrain and the tuning it was asked for with, by none of the planner's own working. It
 * is what every CurbPlanner's plans are held to (CurbPlanner::plan), and what a CurbSchedule has to
 * be for Executor to follow it:
 *
 *  - its form: a wheel for every leg and a sample every sample_cm of travel, from where the robot
 *    stands along the heading it was asked for; every number a number; each wheel's events in their
 *    order, its keep-off window the one its own rolling gives (keep_off_window), the sets off the
 *    ground those the events say, and no lift waiting for a landing that comes after it;
 *  - its poses, at every sample from the level-in's end on, and through every planned stop's
 *    re-pose: every leg reaches, the belly is clear, the robot stands min_stability_margin inside
 *    its wheels braking and speeding up, no wheel carries it inside its keep-off window, no set is
 *    off the ground that is never lifted together, the chassis heights left to it are
 *    min_corridor_cm, and the base is inclined no more than max_planned_tilt_deg;
 *  - its rates, at the speed it plans: the drive's acceleration and deceleration, from the speed
 *    the robot moves at; the chassis' height, the centre wheels and the seat; the base's turn rate
 *    and its change; never under the floor speed but about a planned stop (or with
 *    allow_slow_crossing), and never at rest elsewhere;
 *  - its timing: the level-in given the time the legs take, every lift begun after it and early
 *    enough that the wheel is over the edge as it comes to it, every landing given as long as it
 *    takes.
 *
 * A plan that passes is one the robot can follow as the model has it. How a robot does that lags
 * its commands is dry_run's and exec_dry_run's to say (rammp_curb_sim), and what it meets on the
 * way that the plan did not have, the executor's own watches'.
 */
namespace rammp::curb {

/** What check_plan found. */
struct PlanCheck {
  /** What is wrong with it, the first few (kMostSaid) said; none: it may be driven. */
  std::vector<std::string> wrong;
  /** How many there are, said or not. */
  int num_wrong = 0;

  static constexpr int kMostSaid = 8;
  bool is_ok() const { return num_wrong == 0; }
};

/**
 * Holds plan to all of the above for the crossing in asks for. A refusal is no plan to drive, and
 * is not ok. Never fails on a plan that is damaged, whatever is in it: it says so.
 */
PlanCheck check_plan(const PlannerInput &in, const CurbSchedule &plan);

} // namespace rammp::curb
