#pragma once

#include <string_view>

#include "rammp_curb/planner.hpp"
#include "rammp_curb/schedule.hpp"

/**
 * A planner of curb crossings, behind one interface: what makes a CurbSchedule of a PlannerInput.
 * The executor follows whichever made it, and the dry runs run it, so that planners can be put in
 * each other's place and compared on the same crossings.
 *
 * One of your own:
 *
 *     class Mine : public rammp::curb::CurbPlanner {
 *     public:
 *       Mine() : CurbPlanner("mine", "What it does, in a sentence.") {}
 *     protected:
 *       rammp::curb::CurbSchedule make(const rammp::curb::PlannerInput &in) const override;
 *     };
 *     const Mine mine;
 *
 * It is then found by its name wherever a planner is chosen by one, for as long as it lives. (In a
 * library, an object that nothing refers to is left out of the program: one of this library's own is
 * a function's, and named in CurbPlanner::first, as steady_planner is.)
 *
 * make has PlanModel to ask what a pose allows (planner.hpp) and plan_parts.hpp to put a plan
 * together with. What it makes is not taken on trust: plan() refuses whatever check_plan finds
 * something wrong with, so that no planner, however it comes by its plans, sends the robot where
 * the model has it tip, reach too far or set a wheel on the edge.
 */
namespace rammp::curb {

class CurbPlanner {
public:
  CurbPlanner(const CurbPlanner &) = delete;
  CurbPlanner &operator=(const CurbPlanner &) = delete;
  virtual ~CurbPlanner();

  /** Its name: words in lower case, joined ("per-wheel"). */
  std::string_view name() const { return name_; }
  /** What it is, in a sentence. */
  std::string_view help() const { return help_; }

  /**
   * The crossing in asks for, planned: a plan to drive, or a refusal whose summary says why. From
   * any thread, and several at once.
   *
   * Every planner is given what plan_crossing takes care of by itself: an input that is none is
   * refused (problem); the seat is planned over the rider's share of its reach and then over the
   * whole (seat_reach_share), at the rider's height and then at the fallback's (seat_fallback); and
   * a plan check_plan finds something wrong with is refused.
   */
  CurbSchedule plan(const PlannerInput &in) const;

  /**
   * All there are -- the library's own, and those made since -- in no order: for (const CurbPlanner
   * *p = first(); p; p = p->next()). One is made, or gone, only while nobody looks.
   */
  static const CurbPlanner *first();
  const CurbPlanner *next() const { return next_; }
  /** The one of this name, whatever its letters' case; none, a null pointer. */
  static const CurbPlanner *find(std::string_view name);

protected:
  /** name and help are kept as they are given: literals. */
  CurbPlanner(const char *name, const char *help);

  /**
   * Makes the plan, or refuses: plan_class, and in summary why. in is whole (problem found
   * nothing), and its seat as it is to be planned with. From any thread, and several at once.
   */
  virtual CurbSchedule make(const PlannerInput &in) const = 0;

private:
  friend class PerWheelPlanner;
  /** It does all that plan() does for a planner by itself (plan_crossing). */
  virtual bool is_whole() const { return false; }

  const char *name_;
  const char *help_;
  const CurbPlanner *next_ = nullptr;
};

/**
 * "per-wheel", the one a crossing is planned with unless another is asked for: plan_crossing, a
 * search over the centre wheels' walks, the speed and the base's tilt.
 */
const CurbPlanner &per_wheel_planner();

/**
 * "steady": one speed, one height where the legs allow it, the base level, and each centre wheel
 * forward while its side's front wheel crosses and aft while the rear one does; the fastest of a few
 * such plans, tried in turn. It searches nothing else, so it plans in a tenth of a second or so and
 * refuses what takes a tilt, a stop or a finer walk: something to compare a planner with, and an
 * example of one.
 */
const CurbPlanner &steady_planner();

} // namespace rammp::curb
