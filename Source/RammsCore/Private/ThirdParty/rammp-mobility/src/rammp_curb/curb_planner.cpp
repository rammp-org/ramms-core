#include "rammp_curb/curb_planner.hpp"

#include <algorithm>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "rammp_curb/check_plan.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/clock.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
/** The list of them all: its first, and what guards it. */
struct List {
  std::mutex mutex;
  const CurbPlanner *first = nullptr;
};
// (A function's own, so that it is there before the first planner of any file is made; and never
// destroyed, for one that outlives it.)
List &list() {
  static List &all = *new List;
  return all;
}
char lower(char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }

/** One way of holding the seat for a crossing: over so much of its reach, at such a height. */
struct SeatWay {
  bool fallback = false;
  bool whole_reach = true;
};
} // namespace

CurbPlanner::CurbPlanner(const char *name, const char *help)
    : name_(name)
    , help_(help) {
  const std::scoped_lock lock(list().mutex);
  next_ = list().first;
  list().first = this;
}

CurbPlanner::~CurbPlanner() {
  const std::scoped_lock lock(list().mutex);
  const CurbPlanner *before = nullptr;
  for (const CurbPlanner *at = list().first; at && at != this; at = at->next_) {
    before = at;
  }
  if (!before) {
    list().first = next_;
  } else {
    const_cast<CurbPlanner *>(before)->next_ = next_;
  }
}

const CurbPlanner *CurbPlanner::first() {
  // (The library's own are made when they are first asked for.)
  per_wheel_planner();
  steady_planner();
  const std::scoped_lock lock(list().mutex);
  return list().first;
}

const CurbPlanner *CurbPlanner::find(std::string_view name) {
  for (const CurbPlanner *at = first(); at; at = at->next()) {
    const std::string_view its = at->name();
    if (std::equal(name.begin(), name.end(), its.begin(), its.end(),
                   [](char a, char b) { return lower(a) == lower(b); })) {
      return at;
    }
  }
  return nullptr;
}

CurbSchedule CurbPlanner::plan(const PlannerInput &in) const {
  if (whole_) {
    return make(in);
  }
  const double started = clock_seconds();
  CurbSchedule out;
  if (const std::string bad = problem(in); !bad.empty()) {
    out.summary = text("not an input to plan from: %s", bad);
  }
  // The seat as the rider has it first; where no crossing plans so, over its whole reach, and then
  // at the crossing's own height.
  const ModelSeat &seat = in.model.seat;
  const double share = clamp(in.seat_reach_share, 0.0, 1.0);
  std::vector<SeatWay> ways;
  if (!out.summary.empty()) {
    out.seat_height_cm = seat.height_cm;
    out.seat_x_range = seat.x_range;
  } else {
    for (const bool fallback : {false, true}) {
      if (fallback && (!in.seat_fallback.set || !seat.has)) {
        continue;
      }
      if (seat.shifts() && share < 1.0 - 1e-6) {
        ways.push_back({fallback, false});
      }
      ways.push_back({fallback, true});
    }
  }
  std::vector<std::string> refusals;
  double first_ms = 0.0; // what the plans at the rider's height took
  for (const SeatWay &way : ways) {
    if (way.fallback && first_ms <= 0.0) {
      first_ms = 1000.0 * (clock_seconds() - started);
    }
    PlannerInput asked = in;
    asked.seat_fallback = PlannerInput::SeatFallback();
    asked.seat_reach_share = 1.0;
    ModelSeat &at = asked.model.seat;
    if (way.fallback) {
      at.height_cm = in.seat_fallback.height_cm;
      at.x_range = in.seat_fallback.x_range;
    }
    if (!way.whole_reach) {
      at.x_range[1] = at.x_range.x() + share * (at.x_range.y() - at.x_range.x());
    }
    out = make(asked);
    if (out.is_valid()) {
      PlanCheck found = check_plan(asked, out);
      found = found.is_ok() ? rehearse_plan(asked, out) : found;
      if (!found.is_ok()) {
        const std::string what = found.wrong.empty() ? std::string("?") : found.wrong.front();
        CurbSchedule refused;
        refused.summary = text("its plan does not pass the check: %s (%d thing%s in all)", what,
                               found.num_wrong, found.num_wrong == 1 ? "" : "s");
        refused.plan_work = out.plan_work;
        refused.lines = std::move(out.lines);
        for (const std::string &line : found.wrong) {
          refused.lines.push_back("wrong: " + line);
        }
        out = std::move(refused);
      }
    }
    // (Its whole reach there, whatever share of it was planned over.)
    out.seat_height_cm = at.height_cm;
    out.seat_x_range = way.fallback ? in.seat_fallback.x_range : seat.x_range;
    if (out.is_valid()) {
      out.seat_fallback = way.fallback;
      if (way.fallback) {
        out.seat_fallback_why = text("no crossing plans with the seat at %.1f cm", seat.height_cm);
        out.seat_first_plan_ms = first_ms;
      }
      break;
    }
    if (count(ways) > 1) {
      refusals.push_back(text("the seat at %.1f cm, %+.1f..%+.1f cm: refused: %s", at.height_cm,
                              at.x_range.x(), at.x_range.y(), out.summary));
    }
  }
  out.planner = name_;
  out.plan_ms = 1000.0 * (clock_seconds() - started);
  const std::string head =
      out.is_valid()
          ? text("%s plan: %s; floor %.1f cm/s, margin %.2f cm, corridor %.2f cm, tilt %.2f deg, "
                 "%d planned stop%s, crossing %.1f s; planned in %.1f ms",
                 name_, plan_class_name(out.plan_class), out.v_floor, out.min_margin,
                 out.narrowest_corridor_cm, out.planned_max_tilt_deg, out.planned_stops,
                 out.planned_stops == 1 ? "" : "s", out.planned_crossing_seconds, out.plan_ms)
          : text("%s plan refused: %s (planned in %.1f ms)", name_, out.summary, out.plan_ms);
  out.lines.push_back(head);
  for (std::string &line : refusals) {
    out.lines.push_back(std::move(line));
  }
  if (out.is_valid()) {
    out.summary = head;
  }
  return out;
}

/** plan_crossing, as a CurbPlanner. */
class PerWheelPlanner final : public CurbPlanner {
public:
  PerWheelPlanner()
      : CurbPlanner("per-wheel", "Every wheel crosses on its own: a search over the centre wheels' "
                                 "walks, the speed, and the base's tilt where level does not do.") {
    whole_ = true;
  }

private:
  CurbSchedule make(const PlannerInput &in) const override { return plan_crossing(in); }
};

const CurbPlanner &per_wheel_planner() {
  // (Never destroyed: a plan may still be made as the program ends.)
  static const PerWheelPlanner &planner = *new PerWheelPlanner;
  return planner;
}

} // namespace rammp::curb
