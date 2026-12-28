#include "rammp_curb/plan_task.hpp"

#include <memory>
#include <utility>

#include "rammp_support/clock.hpp"
#include "rammp_support/setting.hpp"
#include "rammp_support/workers.hpp"

namespace rammp::curb {
namespace {
rammp::Setting<int> setting_plan_in_step(
    "Curb.PlanInStep", 0,
    "1: a plan is waited for where it is asked for (the caller held until it is done), so it is "
    "taken on the same tick in every run: for runs that must repeat exactly, in a simulation that "
    "waits for its controller. 0 (the default): planned in the background and taken on the tick "
    "that finds it done, which turns on the machine's load.");
} // namespace

PlanTask::~PlanTask() {
  // The task owns its input; nothing here outlives it, but a plan under way at shutdown is waited
  // for rather than left running against a module that is going away. One that nobody has begun
  // never is.
  task_.drop();
}

void PlanTask::launch(const PlannerInput &in, const CurbPlanner &planner) {
  const double started = clock_seconds();
  // The planner keeps references into its input (the robot model's tables):
  // the task owns the copy for as long as it runs.
  const auto copy = std::make_shared<const PlannerInput>(in);
  task_ = rammp::Task<CurbSchedule>::start([copy, &planner]() { return planner.plan(*copy); });
  pending_ = true;
  launched_at_ = started;
  taken_at_ = 0.0;
  // (Stamped before the in-step wait on purpose: the copy and the hand-off
  // only.)
  last_launch_seconds_ = clock_seconds() - started;
  last_held_seconds_ = 0.0;
  if (setting_plan_in_step.get() != 0) {
    // (Curb.PlanInStep: done before the caller goes on, so the tick
    // that takes it is the same in every run.)
    const double from = clock_seconds();
    task_.wait();
    last_held_seconds_ = clock_seconds() - from;
  }
}

void PlanTask::put_done(CurbSchedule made) {
  wait();
  task_ = rammp::Task<CurbSchedule>::done(std::move(made));
  pending_ = true;
  launched_at_ = clock_seconds();
  taken_at_ = 0.0;
  last_launch_seconds_ = 0.0;
  last_held_seconds_ = 0.0;
}

bool PlanTask::is_ready() const { return pending_ && task_.is_valid() && task_.is_done(); }

bool PlanTask::take(CurbSchedule &out) {
  if (!is_ready()) {
    return false;
  }
  out = std::move(task_.result());
  task_ = {};
  pending_ = false;
  taken_at_ = clock_seconds();
  return true;
}

void PlanTask::wait() const {
  if (task_.is_valid()) {
    task_.wait();
  }
}

double PlanTask::pending_seconds() const {
  if (launched_at_ <= 0.0) {
    return 0.0;
  }
  return (pending_ ? clock_seconds() : taken_at_) - launched_at_;
}

} // namespace rammp::curb
