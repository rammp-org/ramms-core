#pragma once

#include <string>

#include "rammp_curb/level.hpp"
#include "rammp_curb/planner.hpp"
#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"

/**
 * Out of a crossing the way it came.
 *
 * A robot that rolls backward off a curb crosses it: from the surface it was on its way to, to the
 * one it came from, its rear wheels first. So nothing here is a second controller. The robot is
 * looked at from its other end (turned_about: what was forward is aft, the right is the left, the
 * near surface is the far one), and in that frame it is an ordinary crossing, which the executor
 * drives with every check it has. What it goes by is the plan it was crossing on, the other way
 * round (back_out_plan): the robot stood in each of those poses on its way here.
 */
namespace rammp::curb {

struct ExecMeasure;
struct ExecCommand;

/**
 * How fast (cm/s) a robot backs out: the first of these at which it can. A crossing's poses hold
 * the robot this slow whichever way it goes, its wheels being off the ground for less of the way
 * than they were.
 */
constexpr double kBackOutSpeeds[] = {10.0, 7.0, 5.0, 3.0};

/** The same robot, model or terrain, seen from the robot's other end. */
RobotModel turned_about(const RobotModel &model);
Terrain turned_about(const Terrain &terrain);
/** ...and what a plan is made from: the robot where it stands, its terrain, the stance it ends in. */
PlannerInput turned_about(const PlannerInput &in);
/** ...what is measured of it, and what it is sent. */
ExecMeasure turned_about(const ExecMeasure &measure);
ExecCommand turned_about(const ExecCommand &command);

/**
 * plan, made from in and followed to come_cm of its travel (S), the other way: a plan for turned_about(in),
 * its S = 0 where plan ends and its end where plan's robot was first level, short of the first
 * wheel's window. Each wheel leaves the ground where plan has it loaded and is down again where
 * plan lifts it (or as soon as it has the time to be, past its window); the poses are plan's.
 * False, and why, where it does not pass what any plan is put to (check_plan, but for how a
 * crossing begins). Of what plan has further on than come_cm nothing is asked: the robot has not
 * been there, and does not come by there.
 */
bool back_out_plan(const PlannerInput &in, const CurbSchedule &plan, double come_cm,
                   CurbSchedule &out, std::string &out_why);

} // namespace rammp::curb
