#pragma once

#include <cstdint>
#include <string>

#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"

/**
 * The rider's stick in a crossing (StickSpec), read as plain C++ so
 * that it can be tested on made-up input.
 */
namespace rammp::curb {

/**
 * Paused by the stick with nothing moving for this long (s), the crossing
 * holds every wheel where it stands, braked where it has a brake.
 */
constexpr double kPauseHoldSeconds = 0.5;

/** Where the crossing can steer, the stick reads forward as far round from straight ahead (deg). */
constexpr double kSteeringSectorDeg = 80.0;

/** What the rider asks of a crossing with the stick. */
enum class StickIntent : std::uint8_t {
  /** Held forward: go on, at StickGate::get_scale of the plan's speed. */
  FORWARD,
  /** At rest, or forward too little to go. */
  LET_GO,
  /** Pushed to one side, or forward too far round to one side. */
  SIDEWAYS,
  /** Pulled back. */
  BACK,
};

const char *stick_intent_name(StickIntent intent);

/**
 * The stick, read once a tick. It reads forward once pushed past engage_fraction within
 * forward_sector_deg of straight ahead, and stays forward until it has been under release_fraction,
 * or out of that sector, for release_seconds -- keeping the share it last had meanwhile -- so that
 * a hand that wavers does not stop the robot. Out of forward it reads what it is at once: at rest
 * (under release_fraction, or forward under engage_fraction), back (within forward_sector_deg of
 * straight back) or sideways.
 */
class StickGate {
public:
  void reset();

  /**
   * One tick of dt (s): Forward, turn and strafe as the drive controls
   * carry them, each -1..1 (forward, turning right, to the right). steering: the crossing can steer
   * now (StickStage::can_steer): forward is then as far round as kSteeringSectorDeg, and how far
   * the stick is to the side is a turn (get_turn). at_rest: the robot stands
   * (StickStage::at_rest; get_back_at_rest_seconds).
   */
  StickIntent step(const StickSpec &settings, double forward, double turn, double strafe, double dt,
                   bool steering = false, bool at_rest = false);

  StickIntent get_intent() const { return intent_; }
  /** Held forward, how far (0..1): the share of the plan's speed asked for; else 0. */
  double get_scale() const { return scale_; }
  /**
   * How far to the side the stick asks to turn, where the crossing can steer (-1..1, positive to
   * the right): nothing within release_fraction, and all of it at the end of its travel.
   */
  double get_turn() const { return turn_; }
  /** How long (s) the stick has read what it reads now, without a break. */
  double get_seconds() const { return seconds_; }
  /** How long (s) the stick has read back without a break; 0 when it does not. */
  double get_back_seconds() const { return intent_ == StickIntent::BACK ? seconds_ : 0.0; }
  /**
   * How long (s) it has been held back as far as going forward takes (engage_fraction), the robot
   * at rest: what backs out of a crossing. Pulled back to stop, the robot does not set off backward
   * the moment it stands.
   */
  double get_back_at_rest_seconds() const { return back_rest_seconds_; }
  /**
   * How long (s) the stick has read anything but forward -- let go, sideways or back, whichever,
   * changing among them -- without a break; 0 while it reads forward (through a waver shorter than
   * release_seconds too). From Reset, the time since.
   */
  double get_out_of_forward_seconds() const { return off_seconds_; }

private:
  StickIntent intent_ = StickIntent::LET_GO;
  double scale_ = 0.0;
  double turn_ = 0.0;
  /** Held forward, how long (s) it has been out of forward. */
  double out_seconds_ = 0.0;
  double seconds_ = 0.0;
  double off_seconds_ = 0.0;
  double back_rest_seconds_ = 0.0;
};

/** Where a crossing is, for what the stick does to it. */
struct StickStage {
  /** A leg has moved for the curb: the level-in has begun. */
  bool legs_moved = false;
  /** A wheel has begun to cross, or every wheel is across (settling). */
  bool crossing = false;
  /** The level-in is done. */
  bool levelled = false;
  /** The robot is at rest: its command at 0 and its chassis measured still. */
  bool at_rest = false;
  /**
   * Nothing left of the crossing needs the robot to travel: every wheel is across, or off the
   * ground past its window, over the far surface where it may be set down -- the rear wheels, the
   * last to cross, can touch down there (Executor::can_finish_in_place; a
   * per-wheel crossing only).
   */
  bool rear_can_land = false;
  /**
   * The crossing is finishing in place already (StickAction::FINISH_IN_PLACE
   * taken on an earlier tick).
   */
  bool finishing_in_place = false;
  /**
   * The robot may turn: every wheel is across, or up and clear on its way over
   * (Executor::can_steer; a per-wheel crossing only).
   */
  bool can_steer = false;
  /**
   * On its way back out of the crossing (Executor::is_going_back): the stick is read the other way
   * round, StickGate given its forward with the sign changed, so that forward here is pulled back.
   */
  bool going_back = false;
  /** It may be sent the other way (Executor::can_turn_about; a per-wheel crossing only). */
  bool can_turn_about = false;
};

/** What the stick does to a crossing on a tick. */
enum class StickAction : std::uint8_t {
  /** Go on, at StickDecision::scale of the plan's speed. */
  GO,
  /** Brake to rest and wait (the crossing's phase Paused). */
  PAUSE,
  /** End the crossing and hand the robot back to its drive mode. */
  CANCEL,
  /**
   * Brake to rest and finish the crossing where the robot stands: the landings left, the legs and
   * the seat to the plan's end pose at their own rates; then end it and hand back as a finish does
   * -- the drive mode takes the stick from there (hand_back_waits, hand_back_needs_centre). Once
   * taken it holds to the end, whatever the stick: going on along the plan from a pose the legs
   * have left would pull them back to it.
   */
  FINISH_IN_PLACE,
  /**
   * The other way (Executor::turn_about): back out of the crossing, or, going back, on over the curb
   * again. The stick is read the other way round from then on (StickStage::going_back), afresh
   * (StickGate::reset). Asked each tick for as long as the stick is held so: where there is no way
   * back, that is found out once and kept to until the stick leaves back.
   */
  TURN_ABOUT,
};

struct StickDecision {
  StickAction action = StickAction::PAUSE;
  /** Go: the share of the plan's speed the stick asks. */
  double scale = 0.0;
  /** Where the crossing can steer: how far to the side the stick asks to turn (StickGate). */
  double turn = 0.0;
  /**
   * Pause and FINISH_IN_PLACE: the status line, saying why and what the
   * stick does next; Cancel: why, for the log.
   */
  std::string why;
};

/** The status line while a crossing finishes in place (StickAction:: FINISH_IN_PLACE). */
const char *finishing_in_place_why();

/**
 * What the stick, as gate reads it now, does to a crossing at stage. Once
 * finishing in place, that, whatever the stick. Held forward, go at its
 * share. With the rear wheels able to touch down on the far surface (nothing
 * left needs the robot to travel), anything else -- let go, sideways or back
 * -- read for finish_in_place_confirm_seconds without a break finishes in place
 * (a robot paused short of there that rolled on into it, the stick long let
 * go, at once); until then it pauses, and forward again goes on along the
 * plan. Before any leg has moved for the curb, back or sideways read for
 * release_seconds cancels. Where the crossing can steer, the stick to one side turns the robot:
 * held forward as well it goes on turning; to the side alone it pauses, or finishes in place, as
 * above. Levelled in with no wheel yet lifted, back read for cancel_hold_seconds with the robot at
 * rest cancels; with one, it sends the robot back out of the crossing, where it can go
 * (can_turn_about) -- and there, read the other way round, forward for release_seconds sends it on
 * again. Anything else pauses.
 */
StickDecision decide_stick(const StickSpec &settings, const StickGate &gate,
                           const StickStage &stage);

/**
 * At the end of a crossing (Done), whether its hand-back to the drive mode waits on the stick:
 * while it reads back. The robot is never handed to a drive mode with the stick pulled back -- that
 * mode would reverse it at once, back over the curb it has just crossed (or into its face): the
 * crossing holds it where it is ("Finished -- release the stick to drive") until the stick leaves
 * back.
 */
bool hand_back_waits(const StickGate &gate);
/**
 * The same after a way back out of a crossing (StickStage::going_back), which ends with the stick
 * held back: it is not handed on either, until the stick is at centre or forward of it (forward: how
 * far the stick itself is pushed forward, centre_band: hand_back_needs_centre). The robot is to be
 * braked to rest meanwhile (Executor::set_operator, paused).
 */
bool hand_back_waits(const StickGate &gate, bool going_back, double forward, double centre_band);
/** The status line meanwhile. */
const char *hand_back_wait_why();

/**
 * Handed back with the stick's forward at forward (-1..1, as drive.forward carries it): whether
 * drive.forward must come back to centre before it drives the mode handed back to -- held at all
 * backward, beyond the controls' centre band (centre_band), it must: what a stick held
 * back-and-sideways commands is not handed on; its sideways part is. Centred or forward, nothing
 * waits: a stick held forward drives on.
 */
bool hand_back_needs_centre(double forward, double centre_band);

/**
 * A crossing's hold time (s) one tick of dt on: counted while it holds, kept as it is while the
 * rider's stick pauses it (letting go and pushing again does not restart a hold's timeout), and 0
 * otherwise.
 */
double step_hold_seconds(bool holding, bool paused, double seconds, double dt);

} // namespace rammp::curb
