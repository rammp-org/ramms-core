#include "rammp_curb/stick.hpp"

#include <string>

#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
const char *finishing_in_place_why() {
  // What it is doing, and that the stick drives again once it is done (the
  // drive mode takes it, as after any finish).
  return "Finishing in place: settling into the driving pose -- the stick takes over when it is "
         "done";
}

const char *hand_back_wait_why() { return "Finished -- release the stick to drive"; }

const char *stick_intent_name(StickIntent intent) {
  switch (intent) {
  case StickIntent::FORWARD:
    return "forward";
  case StickIntent::SIDEWAYS:
    return "sideways";
  case StickIntent::BACK:
    return "back";
  default:
    return "let go";
  }
}

void StickGate::reset() {
  intent_ = StickIntent::LET_GO;
  scale_ = 0.0;
  out_seconds_ = 0.0;
  seconds_ = 0.0;
  off_seconds_ = 0.0;
  back_rest_seconds_ = 0.0;
  turn_ = 0.0;
}

StickIntent StickGate::step(const StickSpec &settings, double forward, double turn, double strafe,
                            double dt, bool steering, bool at_rest) {
  dt = max(0.0, dt);
  const double release = clamp(static_cast<double>(settings.release_fraction), 0.0, 1.0);
  const double engage = clamp(static_cast<double>(settings.engage_fraction), release, 1.0);
  // (Where the crossing can steer, the stick is to one side to turn, not to stop.)
  const double sector =
      clamp(steering ? max(kSteeringSectorDeg, static_cast<double>(settings.forward_sector_deg))
                     : static_cast<double>(settings.forward_sector_deg),
            0.0, 89.0);
  const double side = sqrt(turn * turn + strafe * strafe);
  const double size = sqrt(forward * forward + side * side);
  // How far round from straight ahead the stick points (deg): 0 ahead, 180
  // back.
  const double round = size > 1e-6 ? rad_to_deg(atan2(side, forward)) : 0.0;
  const bool ahead = round <= sector + 1e-9;
  // To the side past where it is at rest, from there on.
  turn_ = steering && release < 1.0 && abs(turn) > release
              ? sign(turn) * min(1.0, (abs(turn) - release) / (1.0 - release))
              : 0.0;

  if (intent_ == StickIntent::FORWARD) {
    const bool still = ahead && forward >= release;
    out_seconds_ = still ? 0.0 : out_seconds_ + dt;
    if (still) {
      scale_ = clamp(forward, 0.0, 1.0);
    }
    if (still || out_seconds_ < settings.release_seconds) {
      // Held forward still -- or wavering, on at the share it had.
      seconds_ += dt;
      off_seconds_ = 0.0;
      back_rest_seconds_ = 0.0;
      return intent_;
    }
  }
  StickIntent now = StickIntent::FORWARD;
  if (ahead && forward >= engage) {
    scale_ = clamp(forward, 0.0, 1.0);
  } else {
    now = size < release || ahead
              ? StickIntent::LET_GO
              : (round >= 180.0 - sector - 1e-9 ? StickIntent::BACK : StickIntent::SIDEWAYS);
    scale_ = 0.0;
  }
  out_seconds_ = 0.0;
  seconds_ = now == intent_ ? seconds_ + dt : dt;
  // Out of forward: counted on through let go, sideways and back alike.
  off_seconds_ = now == StickIntent::FORWARD ? 0.0 : off_seconds_ + dt;
  intent_ = now;
  back_rest_seconds_ =
      now == StickIntent::BACK && at_rest && size >= engage ? back_rest_seconds_ + dt : 0.0;
  return intent_;
}

StickDecision decide_stick(const StickSpec &settings, const StickGate &gate,
                           const StickStage &stage) {
  StickDecision out;
  const StickIntent intent = gate.get_intent();
  out.turn = stage.can_steer && intent != StickIntent::BACK ? gate.get_turn() : 0.0;
  // Finishing in place already: on so to the end, whatever the stick. Held forward again, going on
  // along the plan would pull the legs, which have left its schedule, back to it.
  if (stage.finishing_in_place) {
    out.action = StickAction::FINISH_IN_PLACE;
    out.why = finishing_in_place_why();
    return out;
  }
  if (intent == StickIntent::FORWARD) {
    out.action = StickAction::GO;
    out.scale = gate.get_scale();
    return out;
  }
  // Nothing left of the crossing needs the robot to travel -- the rear wheels can touch down on the
  // far surface: let go, sideways or back, the robot is braked to rest and the rest of the crossing
  // made where it stands, rather than held paused on the rider. Not on a waver, though: out of
  // forward for finish_in_place_confirm_seconds first, a pause meanwhile (braked as any pause),
  // from which forward again goes on along the plan. A robot paused short of there that rolled on
  // into it (or a pause that began past it), the stick long out of forward, finishes so at once.
  if (stage.rear_can_land) {
    if (gate.get_out_of_forward_seconds() >= settings.finish_in_place_confirm_seconds) {
      out.action = StickAction::FINISH_IN_PLACE;
      out.why = finishing_in_place_why();
      return out;
    }
    out.why =
        stage.going_back
            ? "Paused: let go, it ends where the robot stands -- pull back to go on back"
            : "Paused: let go, the crossing finishes where the robot stands -- push forward to "
              "go on";
    return out;
  }
  const bool back = intent == StickIntent::BACK;
  // Nothing moved for the curb yet: the rider turning or backing away from it -- once the stick has
  // read so for release_seconds, as letting go is read, so that a stick on its way forward that
  // passes off the axis, or a bump, does not cancel.
  if (!stage.legs_moved && (back || intent == StickIntent::SIDEWAYS)) {
    if (gate.get_seconds() >= settings.release_seconds) {
      out.action = StickAction::CANCEL;
      out.why = back ? "the rider pulled the stick back before any leg moved"
                     : "the rider pushed the stick to the side before any leg moved";
      return out;
    }
    out.why = back ? "Paused: pulled back -- held so, it cancels the crossing"
                   : "Paused: pushed to the side -- held so, it cancels the crossing";
    return out;
  }
  // Levelled in with no wheel lifted: held back, at rest, back out -- the
  // drive mode takes the legs back to its stance.
  if (back && !stage.crossing) {
    const bool ready = stage.at_rest && stage.levelled;
    if (ready && gate.get_back_seconds() >= settings.cancel_hold_seconds) {
      out.action = StickAction::CANCEL;
      out.why =
          "the rider held the stick back with no wheel lifted: the legs back to the drive stance";
      return out;
    }
    out.why =
        ready
            ? text("Paused: hold the stick back %.1f s more to cancel",
                   max(0.0, settings.cancel_hold_seconds - gate.get_back_seconds()))
            : std::string("Paused: held back -- it cancels once the robot is at rest, levelled in");
    return out;
  }
  if (back) {
    // A wheel has begun to cross: the other way, once the robot stands with every wheel down or up.
    // (Forward again, the way it set out, needs no second thought: no longer than letting go does.)
    if (!settings.back_out && !stage.going_back) {
      out.why = "Paused: a wheel has begun to cross -- push forward to finish";
      return out;
    }
    const double hold = stage.going_back ? settings.release_seconds : settings.cancel_hold_seconds;
    const double held = gate.get_back_at_rest_seconds();
    if (stage.at_rest && stage.can_turn_about && held >= hold) {
      out.action = StickAction::TURN_ABOUT;
      out.why = stage.going_back ? "the rider pushed the stick forward: on over the curb again"
                                 : "the rider held the stick back: back out of the crossing";
      return out;
    }
    out.why = stage.going_back
                  ? std::string("Paused: held forward -- it goes on over the curb once "
                                "the robot is at rest")
              : stage.at_rest && stage.can_turn_about
                  ? text("Paused: hold the stick back %.1f s more to back out of the crossing",
                         max(0.0, hold - held))
                  : std::string(
                        "Paused: held back -- it backs out of the crossing once the robot stands, "
                        "every wheel down or carried");
  } else if (stage.going_back) {
    out.why = "Paused: pull the stick back to go on back, or push it forward to cross after all";
  } else if (intent == StickIntent::SIDEWAYS) {
    out.why = stage.can_steer
                  ? "Paused: push forward to go on, and to one side as well to turn"
                  : "Paused: steering is locked while crossing -- push forward to go on";
  } else {
    out.why = "Paused: push the stick forward to go on";
  }
  return out;
}

bool hand_back_waits(const StickGate &gate) { return gate.get_intent() == StickIntent::BACK; }

bool hand_back_waits(const StickGate &gate, bool going_back, double forward, double centre_band) {
  return hand_back_waits(gate) || (going_back && hand_back_needs_centre(forward, centre_band));
}

bool hand_back_needs_centre(double forward, double centre_band) { return forward < -centre_band; }

double step_hold_seconds(bool holding, bool paused, double seconds, double dt) {
  return holding ? seconds + dt : (paused ? seconds : 0.0);
}

} // namespace rammp::curb
