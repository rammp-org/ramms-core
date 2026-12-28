#include "rammp_level/arbiter.hpp"

namespace rammp::level {
ArbiterStep Arbiter::tick(const ArbiterInputs &in) {
  // The rules are the header's, in the header's order, and the first that
  // applies ends the tick. Each branch below is one row of that table.
  const bool ready = in.enable && in.mode == Mode::ALLOWED && in.attitude_valid;

  Action action = Action::NONE;
  bool unexpected = false;

  // A start from nothing waits for a stance that is being changed: the
  // drive mode's ramp is rocking the base onto other wheels, and a wanted
  // attitude set walking now would turn the rider on top of that.
  const bool may_start = ready && !in.stance_changing;

  // Where a state with no offsets goes when nothing was handed back: on
  // to levelling if it may, else to the state that says why it waits.
  // Rules 5 and 6 are this and nothing else.
  const auto enter_without_offsets = [&]() {
    if (!in.enable) {
      state_ = State::OFF;
    } else if (may_start) {
      state_ = State::ACTIVE;
      action = Action::START_FROM_ATTITUDE;
    } else if (in.mode == Mode::TAKEN) {
      state_ = State::YIELDED;
    } else {
      state_ = State::SUSPENDED;
    }
  };

  // Rule 3, a taker handing the legs back. The mode is not read: the
  // taker's own mode is still the active one on this tick.
  const auto resume = [&]() {
    if (!in.enable) {
      state_ = State::OFF;
      action = Action::CLEAR;
    } else if (in.resume_has_plane) {
      // The plane is out of the baselines already, so it has to be
      // taken up even with no attitude to level against: held.
      state_ = in.attitude_valid ? State::ACTIVE : State::HOLDING;
      action = Action::ADOPT;
    } else if (in.attitude_valid) {
      state_ = State::ACTIVE;
      action = Action::START_FROM_ATTITUDE;
    } else {
      state_ = State::SUSPENDED;
      action = Action::NONE;
    }
  };

  if (in.cold_reset) {
    // Rule 1. Nothing that was applied can be trusted to still be
    // there, so there is nothing to ramp out or fold: zero at once.
    if (state_ == State::FAULTED) {
      fault_latched_ = true;
      action = Action::CLEAR;
    } else if (may_start) {
      state_ = State::ACTIVE;
      action = Action::START_FROM_ATTITUDE;
    } else {
      state_ =
          !in.enable ? State::OFF : (in.mode == Mode::TAKEN ? State::YIELDED : State::SUSPENDED);
      action = Action::CLEAR;
    }
  } else if (in.yield) {
    // Rule 2. The offsets go into the baselines exactly once: a state
    // that has none (a second yield, a yield while off) folds nothing.
    if (has_offsets()) {
      action = Action::FOLD;
      if (state_ == State::FAULTED) {
        // A fault does not get its levelling back from a crossing.
        fault_latched_ = true;
      } else {
        state_ = in.enable ? State::YIELDED : State::OFF;
      }
    } else if (state_ == State::SUSPENDED) {
      state_ = State::YIELDED;
    }

    if (in.resume && state_ == State::YIELDED) {
      // A take-over refused inside the same call. The hand-back's
      // action is the one reported; only where the hand-back asks
      // for nothing is the fold still the thing to be told, or the
      // law would keep a correction the baselines now hold.
      const Action folded = action;
      resume();
      if (action == Action::NONE) {
        action = folded;
      }
    }
  } else if (in.resume && state_ == State::YIELDED) {
    resume();
  } else if (state_ == State::FAULTED) {
    // Rule 4.
    if (fault_latched_) {
      if (!in.enable) {
        // Switched off: that is what clears the latch.
        state_ = State::OFF;
      }
    } else if (in.correction_zero) {
      fault_latched_ = true;
      action = Action::CLEAR;
    }
  } else if (state_ == State::OFF || state_ == State::YIELDED || state_ == State::SUSPENDED) {
    // Rules 5 and 6.
    enter_without_offsets();
  } else if (in.mode == Mode::TAKEN) {
    // Rule 7. Active, Holding or Releasing, and something took the legs
    // without saying so: fold rather than fight it, and say it was not
    // announced so the shell can sort the motors and warn.
    state_ = State::YIELDED;
    action = Action::FOLD;
    unexpected = true;
  } else if (!in.enable || in.mode == Mode::RELEASE) {
    // Rule 8. Let go gently, and only stop once the base is back on
    // its stance.
    if (state_ != State::RELEASING) {
      state_ = State::RELEASING;
      action = Action::BEGIN_RELEASE;
    } else if (in.correction_zero) {
      state_ = in.enable ? State::SUSPENDED : State::OFF;
      action = Action::CLEAR;
    }
  } else if (state_ == State::RELEASING) {
    // Rule 9. Wanted again part way through a release: go on from
    // where the release had got to, with no restart.
    if (in.attitude_valid) {
      state_ = State::ACTIVE;
    } else {
      state_ = State::HOLDING;
      action = Action::FREEZE;
    }
  } else if (state_ == State::ACTIVE) {
    // Rule 10. A missing attitude comes first: a divergence judged on
    // no reading is not one.
    if (!in.attitude_valid) {
      state_ = State::HOLDING;
      action = Action::FREEZE;
    } else if (in.diverged) {
      state_ = State::FAULTED;
      action = Action::BEGIN_RELEASE;
    }
  } else if (in.attitude_valid) {
    // Rule 11. Holding, and the attitude is back.
    state_ = State::ACTIVE;
    action = Action::COLD_RESUME;
  }

  // The latch belongs to Faulted alone: whatever left it starts anew.
  if (state_ != State::FAULTED) {
    fault_latched_ = false;
  }

  ArbiterStep step;
  step.state = state_;
  step.action = action;
  step.unexpected = unexpected;
  return step;
}
} // namespace rammp::level
