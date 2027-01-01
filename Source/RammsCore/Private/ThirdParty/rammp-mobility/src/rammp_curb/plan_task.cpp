#include "rammp_curb/plan_task.hpp"

#include <atomic>
#include <memory>
#include <utility>
#include <vector>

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
  // for -- until it sees that it is given up -- rather than left running against a module that is
  // going away. One that nobody has begun never is.
  leave_task();
  wait();
}

void PlanTask::leave_task() {
  // (Made, and its thread through with it.)
  std::erase_if(
      left_, [](const Making &m) { return m.state->load() == Making::MADE && m.task.is_done(); });
  if (given_up_) {
    given_up_->store(true, std::memory_order_release);
  }
  given_up_ = {};
  Making::State was = Making::ASKED;
  if (state_ && !state_->compare_exchange_strong(was, Making::DROPPED) && was == Making::BEGUN) {
    left_.push_back({std::move(task_), std::move(state_)});
  } else if (task_.is_valid()) {
    task_.drop();
  }
  task_ = {};
  state_ = {};
}

void PlanTask::launch(const PlannerInput &in, const CurbPlanner &planner) {
  const double started = clock_seconds();
  // The planner keeps references into its input (the robot model's tables):
  // the task owns the copy for as long as it runs.
  const auto copy = std::make_shared<PlannerInput>(in);
  leave_task();
  given_up_ = std::make_shared<std::atomic<bool>>(false);
  copy->given_up = given_up_;
  state_ = std::make_shared<std::atomic<Making::State>>(Making::ASKED);
  task_ = rammp::Task<CurbSchedule>::start([copy, &planner, state = state_]() {
    // (Not begun before the next was asked for, or before the end: planner may be gone.)
    Making::State was = Making::ASKED;
    if (!state->compare_exchange_strong(was, Making::BEGUN)) {
      return CurbSchedule();
    }
    CurbSchedule made = planner.plan(*copy);
    state->store(Making::MADE);
    return made;
  });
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
  state_ = {};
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
  state_ = {};
  pending_ = false;
  taken_at_ = clock_seconds();
  return true;
}

void PlanTask::wait() const {
  if (task_.is_valid()) {
    task_.wait();
  }
  for (const Making &m : left_) {
    m.task.wait();
  }
}

double PlanTask::pending_seconds() const {
  if (launched_at_ <= 0.0) {
    return 0.0;
  }
  return (pending_ ? clock_seconds() : taken_at_) - launched_at_;
}

} // namespace rammp::curb
