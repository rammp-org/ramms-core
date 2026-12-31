#pragma once

#include <string>
#include <vector>

#include "rammp_curb/planner.hpp"
#include "rammp_curb/schedule.hpp"

/**
 * Whether a plan of a crossing may be driven, whoever made it: a look at the plan alone against the
 * robot, the terrain and the tuning it was asked for with, by none of the planner's own working. It
 * is what every planner's plans are held to first (then rehearse_plan; tested_plan is both):
 *
 *  - its form: a wheel for every leg and a sample every sample_cm of travel (0.1 to 2 cm), from
 *    where the robot stands along the heading it was asked for; every number a number; each wheel's
 *    events in their order, its keep-off window the one its own rolling gives (keep_off_window), the
 *    sets off the ground those the events say, no lift waiting for a landing that comes after it,
 *    and every lift for those before it that it needs;
 *    and what it says of itself what it has (its margins, heights, rests, totals and time);
 *  - its level-in: the robot's own (crossing_start), whose stance says when it has to be level, and
 *    whether it gets there on the way, at once, at the speed it has or standing still;
 *  - its poses, at every sample from the level-in's beginning on, and through every planned stop's
 *    re-pose with the centre wheels, the chassis and the seat each going as fast as it goes: every
 *    leg reaches, the belly is clear, the robot stands min_stability_margin inside its wheels
 *    braking and speeding up (levelling in, as far as a stance has to), no wheel carries it inside
 *    its keep-off window, no set is off the ground that is never lifted together, the chassis
 *    heights left to it are min_corridor_cm, and the base is inclined no more than
 *    max_planned_tilt_deg. At its end the robot is as the crossing leaves it: level, its centre
 *    wheels where they were (or, ones too slow for that, as near as they get in the time after the
 *    last wheel's landing), the chassis at the middle of what its legs allow;
 *  - its rates, at the speed it plans: the drive's acceleration and deceleration, from the speed
 *    the robot moves at; the chassis' height, the centre wheels and the seat; the base's turn rate
 *    and its change; timed at the speed it is driven at, or what the seat's shift slows that to;
 *    never under the floor speed but as it sets off and about a planned stop (or with
 *    allow_slow_crossing), and not for long, nor at rest but at a stop; the chassis slower as a
 *    wheel takes load;
 *  - its timing: every lift begun after the level-in, early enough that the wheel is over the edge
 *    as it comes to it, no slower than the chassis comes down on it, and no more than some seconds
 *    before it need be; every landing given as long as it takes; the times it gives those the times
 *    it has for them; and the end no further on than a crossing goes.
 *
 * These are rules, and a plan that breaks none may still come to grief: rehearse_plan says whether
 * it does in the model, and what the robot meets on the way that the plan did not have is for the
 * executor's own watches. A seat is one the plan moves (seat_planned), as fast as it goes; where it
 * is as the crossing begins is not in the input, and it is taken to be where the plan has it.
 */
namespace rammp::curb {

/** What check_plan found. */
struct PlanCheck {
  /**
   * What is wrong with it: the first of each kind (what is wrong at one sample is mostly wrong at
   * the next), the first few of those (kMostSaid); none: it may be driven.
   */
  std::vector<std::string> wrong;
  /** How many things there are, said or not. */
  int num_wrong = 0;

  static constexpr int kMostSaid = 8;
  bool is_ok() const { return num_wrong == 0; }
};

/** Where a plan is taken up. */
enum class PlanFrom {
  /** Its beginning: the robot stands before the curb, in its drive stance. */
  START,
  /** Some way into it, level already: how it begins is not looked at (back_out_plan). */
  MIDWAY,
};

/**
 * Holds plan to all of the above for the crossing in asks for. A refusal is no plan to drive, and
 * is not ok. Whatever is in a plan that is damaged, it says so: it does not fail on it, nor take
 * long. Taken up midway, from_s is the travel (S, cm) it is taken up at: how the robot would have
 * stood short of there, and what it would have lifted, is not looked at.
 */
PlanCheck check_plan(const PlannerInput &in, const CurbSchedule &plan,
                     PlanFrom from = PlanFrom::START, double from_s = 0.0);

/**
 * Drives plan once in the model, with the executor that would drive the robot by it, round a robot
 * whose legs lag as in's tuning has it (exec_dry_run, undisturbed), from where it stands on the
 * terrain it is told with its legs as they are (that they measure up to kMaxPlaneBiasCm off that is
 * the executor's to take up, not the plan's fault): wrong is a run that faults,
 * is held for longer than the curb controller waits or does not end in the time a crossing gets
 * (30 s and twice what is planned from the first lift to the last load, 300 s at most), one in which the levelled
 * robot stands less than min_live_stability_margin_cm inside its wheels, and one in which a wheel
 * meets the terrain or stands in its keep-off window. What check_plan has no rule for shows here,
 * however it comes about.
 *
 * For a plan check_plan finds nothing wrong with. Some tens of milliseconds.
 */
PlanCheck rehearse_plan(const PlannerInput &in, const CurbSchedule &plan);

/**
 * plan, where check_plan and then rehearse_plan find nothing wrong with it for the crossing in asks
 * for; else a refusal that says what they do (its summary the first of it, its lines plan's and all
 * that is said, its work plan's). A refusal comes back as it is.
 */
CurbSchedule tested_plan(const PlannerInput &in, CurbSchedule plan);

} // namespace rammp::curb
