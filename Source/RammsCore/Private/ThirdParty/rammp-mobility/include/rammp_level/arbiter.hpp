#pragma once

#include "rammp_math/fixed_vector.hpp"
#include "rammp_math/math.hpp"

#include "rammp_level/types.hpp"

/**
 * Who has the legs: the level assist's state machine, as plain C++ with no
 * numbers in it. It decides the state (State) and, on the tick a state
 * changes, the one thing to be done (Action); Law::step runs it first each
 * tick and does what it says. It moves nothing itself.
 *
 * THE RULES. Each tick() takes the first rule that applies, top to bottom.
 * "Ready" is enable and Mode == Allowed and attitude_valid. "May start" is
 * Ready and not stance_changing: levelling is not BEGUN while a drive mode's
 * stance is being changed under the legs (the base is rocking onto other
 * wheels by itself; a wanted attitude set walking then turns the rider on top
 * of that). Levelling under way rides a stance change through, and a plane
 * handed back is taken up whatever the stance is about to do. "Has offsets"
 * is Active, Holding, Releasing, or Faulted not yet latched.
 *
 *  1. cold_reset (time ran backwards, the robot was teleported, the legs
 *     changed): whatever was applied is gone at once.
 *       Faulted                    -> FAULTED, latched, Clear
 *       May start                  -> ACTIVE, START_FROM_ATTITUDE
 *       not enable                -> OFF, Clear
 *       else, Mode == Taken        -> YIELDED, Clear
 *       else                       -> SUSPENDED, Clear
 *
 *  2. yield (a curb controller is taking the legs, YieldTo). The offsets go
 *     into the baselines, once:
 *       has offsets, Faulted       -> FAULTED, latched, Fold
 *       has offsets, enable       -> YIELDED, Fold
 *       has offsets, not enable   -> OFF, Fold
 *       Suspended                  -> YIELDED, None
 *       Yielded, Off, latched      -> unchanged, None (nothing to fold)
 *     If resume is set on the same tick and this leaves Yielded, rule 3 is
 *     then applied and its action is the one reported (a take-over refused in
 *     the same call: folded and adopted back with nothing in between) -- but
 *     where rule 3's action is None, a Fold from this rule is still reported:
 *     the offsets did go into the baselines, and the law must be told to zero
 *     its correction. Otherwise the tick ends here, with the action above.
 *
 *  3. resume (the taker hands back, ResumeFrom), only in Yielded; ignored
 *     in every other state (the rules below then apply). Mode is not looked
 *     at on this tick: the taker's mode is still the active one.
 *       not enable                              -> OFF, Clear
 *       resume_has_plane, attitude_valid          -> ACTIVE, Adopt
 *       resume_has_plane, attitude not valid      -> HOLDING, Adopt
 *       no plane, attitude_valid                 -> ACTIVE, START_FROM_ATTITUDE
 *       no plane, attitude not valid             -> SUSPENDED, None
 *
 *  4. Faulted:
 *       latched, not enable       -> OFF, None (switched off: the latch is
 *                                     cleared, and switching on starts anew)
 *       latched                    -> unchanged, None
 *       correction_zero            -> latched, Clear
 *       else                       -> unchanged, None (ramping out)
 *
 *  5. Off:
 *       not enable                -> OFF, None
 *       May start                  -> ACTIVE, START_FROM_ATTITUDE
 *       Mode == Taken              -> YIELDED, None
 *       else                       -> SUSPENDED, None
 *
 *  6. Yielded or Suspended (no offsets):
 *       not enable                -> OFF, None
 *       May start                  -> ACTIVE, START_FROM_ATTITUDE
 *       Mode == Taken              -> YIELDED, None
 *       else                       -> SUSPENDED, None
 *     (A Yielded that sees an allowed mode with no hand-back -- a crossing
 *     aborted, the curb mode left by hand -- starts again cold. The shell
 *     reports Taken for as long as a taker it yielded to holds the legs,
 *     whatever mode is active.)
 *
 *  7. Active, Holding or Releasing, with Mode == Taken and no yield (a path
 *     that forgot to yield): -> YIELDED, Fold, unexpected. The shell folds
 *     each motor whose baseline was left alone and zeroes the offset of each
 *     that was rewritten, and warns.
 *
 *  8. Active, Holding or Releasing, with not enable or Mode == Release:
 *       Releasing, correction_zero -> Clear, and Off (not enable) or
 *                                     Suspended
 *       Releasing                  -> unchanged, None
 *       Active or Holding          -> RELEASING, BEGIN_RELEASE
 *
 *  9. Releasing (and so enable and Mode == Allowed: switched back on, or
 *     the mode came back):
 *       attitude_valid             -> ACTIVE, None (it goes on from where
 *                                     the release had got to)
 *       else                       -> HOLDING, Freeze
 *
 * 10. Active:
 *       not attitude_valid         -> HOLDING, Freeze
 *       diverged                  -> FAULTED (not latched), BEGIN_RELEASE
 *       else                       -> unchanged, None
 *
 * 11. Holding:
 *       attitude_valid             -> ACTIVE, COLD_RESUME
 *       else                       -> unchanged, None
 */
namespace rammp::level {
/** What one tick of the arbiter is told. */
struct ArbiterInputs {
  /** The switch (level.assist): a level, not an edge. */
  bool enable = false;
  /** The active drive mode's kind. */
  Mode mode = Mode::ALLOWED;
  /** The attitude was read and is a number. */
  bool attitude_valid = true;
  /** Once: a taker called YieldTo since the last tick. */
  bool yield = false;
  /** Once: the taker called ResumeFrom since the last tick ... */
  bool resume = false;
  /** ... and the plant took a plane back out of the baselines for the
   *  law to go on with. */
  bool resume_has_plane = false;
  /** Once: time ran backwards, the pose jumped, or the legs changed. */
  bool cold_reset = false;
  /** The law's correction, ride shift and seat trim are all under their
   *  ReleaseDone thresholds (as they stood before this tick). */
  bool correction_zero = false;
  /** The law's divergence watch has tripped. */
  bool diverged = false;
  /** A drive mode's stance is being changed under the legs (a mode
   *  switch under way): no start from nothing meanwhile. */
  bool stance_changing = false;
};

/** What it answers. */
struct ArbiterStep {
  State state = State::OFF;
  Action action = Action::NONE;
  /** Rule 7: the Fold is for a take-over nobody announced. */
  bool unexpected = false;
};

class Arbiter {
public:
  void reset() { *this = Arbiter(); }

  /** One tick of the rules above. */
  ArbiterStep tick(const ArbiterInputs &in);

  State get_state() const { return state_; }
  /** Faulted and done ramping out: off until switched off and on. */
  bool is_fault_latched() const { return state_ == State::FAULTED && fault_latched_; }
  /** Offsets may be non-zero: Active, Holding, Releasing, or a Faulted
   *  not yet latched. */
  bool has_offsets() const {
    return state_ == State::ACTIVE || state_ == State::HOLDING || state_ == State::RELEASING ||
           (state_ == State::FAULTED && !fault_latched_);
  }
  /** The motors should be claimed: every state but Off and a latched
   *  Faulted. */
  bool wants_claim() const { return state_ != State::OFF && !is_fault_latched(); }

private:
  State state_ = State::OFF;
  bool fault_latched_ = false;
};
} // namespace rammp::level
