#pragma once

#include <cstdint>

#include "rammp_math/math.hpp"
#include "rammp_monitor/terrain_check.hpp"

/**
 * What is watched while a robot crosses a curb, whatever drives it across. Each watch keeps the
 * little it has to remember; its tick takes what was measured, and how long (s) the last one is
 * ago, and says what to do:
 *
 *  - TerrainWatch: the ground traced ahead against the terrain it was to cross (check_terrain);
 *  - AttitudeWatch: the base against the attitude it was to have (attitude_error_deg);
 *  - MarginWatch: how far from tipping it is measured to be (rammp_stability);
 *  - LegWatch: a leg against where it was sent;
 *  - SwingWatch: a lifted wheel's rim over the ground traced under it (rim_gap);
 *  - PressWatch: a landing wheel's leg that lifts the robot instead of lowering the wheel;
 *  - ReadingWatch: what is not measured any more;
 *  - runaway_step: a chassis that nothing on the ground holds;
 *  - is_overdue: what takes too long.
 *
 * The thresholds are those of a robot of some 100 kg that crosses at walking pace or slower. What
 * is a robot's own (how far off its attitude it may be, the margin it is to keep) the caller gives.
 *
 * What is no number is past every limit, and past a limit that is none is everything: a reading
 * that went missing, or a division by nothing, is not fine. (PressWatch, which looks for one thing
 * and not for all being well, begins again.) What a watch cannot know, and the caller has to see
 * to (ReadingWatch counts what it is told was not measured):
 *
 *  - a sensor that has stopped but still answers;
 *  - one that answers with nothing: no traces are no ground that is wrong, and nothing under a rim;
 *  - a seat that was not measured (measured_margin takes the caller's word for where it is);
 *  - time that stands still: with every tick 0 long, nothing lasts long enough to be a fault.
 *
 * A watch says what is so now. After a FAULT it says OK again once all is well again: that the
 * robot stops for good is for whoever is told so to remember.
 */
namespace rammp::monitor {

/**
 * What a watch says to do. In order: of several, the greatest is what the robot does.
 */
enum class Verdict : std::uint8_t {
  /** Carry on. */
  OK,
  /** Carry on, slower. */
  SLOW,
  /** Brake to rest, lift nothing, and wait. */
  HOLD,
  /** Stop, and give the crossing up, whatever is said after it. */
  FAULT,
};

/** Past its limit: known to be. */
constexpr bool is_surely_over(double value, double limit) {
  return is_finite(value) && is_finite(limit) && value > limit;
}
constexpr bool is_surely_under(double value, double limit) { return is_surely_over(limit, value); }
/** Past its limit, or not known not to be: one of them is no number (an infinite one included). */
constexpr bool is_over(double value, double limit) {
  return !is_finite(value) || !is_finite(limit) || value > limit;
}
constexpr bool is_under(double value, double limit) { return is_over(limit, value); }

/** What a tick counts for (s) whose length is no number. */
constexpr double kUnknownTickSeconds = 0.04;
/** How long (s) a tick was: none for one that went back. */
constexpr double tick_seconds(double dt) {
  return !is_finite(dt) ? kUnknownTickSeconds : (dt > 0.0 ? dt : 0.0);
}

/**
 * How long (s) a condition has held: tick adds dt while it holds and
 * starts again from 0 when it does not; true once it has held for need.
 */
struct Persist {
  double seconds = 0.0;

  bool tick(bool holds, double dt, double need) {
    seconds = holds ? seconds + tick_seconds(dt) : 0.0;
    return holds && seconds >= need;
  }
  /**
   * The same for what is a fault: of the first tick it holds on no more than kUnknownTickSeconds
   * counts, however long that is. It was not so at the one before, and one reading that is off is
   * not one that stays so. (Slow ticks, 16 to 20 a second, took a single trace for a fault.) Not for
   * what the robot goes on by, a touch say: that would come a slow tick late.
   */
  bool tick_fault(bool holds, double dt, double need) {
    return tick(holds, seconds > 0.0 ? dt : min(tick_seconds(dt), kUnknownTickSeconds), need);
  }
  void reset() { seconds = 0.0; }
};

/**
 * A probe further off its surface than was allowed, for this long (s), is
 * terrain not as detected.
 */
constexpr double kTerrainMismatchSeconds = 0.05;

/** The terrain traced against the terrain that was to be there. */
struct TerrainWatch {
  Persist off;

  /**
   * allowed_cm: how far off its surface a probe may be, but for kTerrainToleranceCm. FAULT once one
   * has been further off for kTerrainMismatchSeconds (check.worst_cm says how far).
   */
  Verdict tick(const TerrainCheck &check, double allowed_cm, double dt) {
    const bool is_off = check.any && is_over(abs(check.worst_cm), allowed_cm + kTerrainToleranceCm);
    return off.tick_fault(is_off, dt, kTerrainMismatchSeconds) ? Verdict::FAULT : Verdict::OK;
  }
  void reset() { off.reset(); }
};

/**
 * How far (deg) the base's attitude is from a planned one, as an inclination: the angle between the
 * two planes the chassis would lie in (pitch, roll each the elevation of its forward and +Y axes,
 * whatever the other is) -- the measured inclination from level when the plan is level. 180, as far
 * off as can be, when one of them is no number.
 */
double attitude_error_deg(const Vec2d &measured_deg, const Vec2d &planned_deg);

/**
 * The base off its planned attitude: by half the fault's angle for kAttitudeSlowSeconds, the robot
 * slows down, until it is kAttitudeReleaseDeg under that again (or at half of it, where there is no
 * so much under it); by the whole of it for kAttitudeFaultSeconds, a fault.
 */
constexpr double kAttitudeSlowSeconds = 0.1;
constexpr double kAttitudeReleaseDeg = 0.25;
constexpr double kAttitudeFaultSeconds = 0.25;

/** The base against its planned attitude: a slip, a wheel off an edge, a landing on something. */
struct AttitudeWatch {
  Persist off;
  Persist half_off;
  bool slow = false;

  /** The error (deg) that slows the robot down, with fault_deg the one that stops it. */
  static constexpr double slow_deg(double fault_deg) { return 0.5 * fault_deg; }
  /** And the one under which it goes on as before. */
  static constexpr double release_deg(double fault_deg) {
    const double from = slow_deg(fault_deg);
    return from > kAttitudeReleaseDeg ? from - kAttitudeReleaseDeg : 0.5 * from;
  }

  /**
   * error_deg (attitude_error_deg, either sign) as measured, which faults, and filtered, which
   * slows: a knock is not to slow the robot. FAULT, SLOW or OK.
   */
  Verdict tick(double error_deg, double filtered_error_deg, double fault_deg, double dt) {
    if (off.tick_fault(is_over(abs(error_deg), fault_deg), dt, kAttitudeFaultSeconds)) {
      return Verdict::FAULT;
    }
    const double filtered = abs(filtered_error_deg);
    if (!slow) {
      slow = half_off.tick(is_over(filtered, slow_deg(fault_deg)), dt, kAttitudeSlowSeconds);
    } else if (is_surely_under(filtered, release_deg(fault_deg))) {
      slow = false;
      half_off.reset();
    }
    return slow ? Verdict::SLOW : Verdict::OK;
  }
  void reset() { *this = AttitudeWatch(); }
};

/**
 * The measured margin under the least it is to have holds the robot; back over it by
 * kMarginReleaseCm, it goes on. Under kMarginFaultCm for kMarginFaultSeconds it faults.
 */
constexpr double kMarginReleaseCm = 0.25;
constexpr double kMarginFaultCm = 0.5;
constexpr double kMarginFaultSeconds = 0.1;

/** The measured stability margin (rammp_stability's measured_margin). */
struct MarginWatch {
  bool hold = false;
  Persist low;

  /** min_live_cm: the least margin (cm) the robot goes on with. FAULT, HOLD or OK. */
  Verdict tick(double margin_cm, double min_live_cm, double dt) {
    if (low.tick_fault(is_under(margin_cm, kMarginFaultCm), dt, kMarginFaultSeconds)) {
      return Verdict::FAULT;
    }
    if (!hold && is_under(margin_cm, min_live_cm)) {
      hold = true;
    } else if (hold && is_surely_over(margin_cm, min_live_cm + kMarginReleaseCm)) {
      hold = false;
    }
    return hold ? Verdict::HOLD : Verdict::OK;
  }
  void reset() { *this = MarginWatch(); }
};

/** A leg this far (cm) from where it should be by now, for this long (s), faults. */
constexpr double kLegErrorFaultCm = 3.0;
constexpr double kLegErrorFaultSeconds = 1.0;

/** A leg against where its commands should have brought it: stalled, slipped, held. */
struct LegWatch {
  Persist off;

  /** error_cm: how far its wheel is from where it should be by now, either sign. */
  Verdict tick(double error_cm, double dt) {
    return off.tick(is_over(abs(error_cm), kLegErrorFaultCm), dt, kLegErrorFaultSeconds)
               ? Verdict::FAULT
               : Verdict::OK;
  }
  void reset() { off.reset(); }
};

/**
 * A lifted wheel's rim this near (cm) the ground traced under it stops the robot; still there after
 * kSwingFaultSeconds, it faults.
 */
constexpr double kSwingFaultCm = 0.5;
constexpr double kSwingFaultSeconds = 0.5;

/** A lifted wheel over what it is lifted over. */
struct SwingWatch {
  Persist low;

  /** gap_cm: rim_gap. FAULT, HOLD or OK. */
  Verdict tick(double gap_cm, double dt) {
    const bool is_low = is_under(gap_cm, kSwingFaultCm);
    if (low.tick(is_low, dt, kSwingFaultSeconds)) {
      return Verdict::FAULT;
    }
    return is_low ? Verdict::HOLD : Verdict::OK;
  }
  void reset() { low.reset(); }
};

/**
 * A landing wheel pressing on the ground (PressWatch): over kPressWindowSeconds its leg went down
 * at least kPressLegCm (chassis frame) while the wheel itself moved no more than kPressWheelCm
 * (world).
 */
constexpr double kPressWindowSeconds = 0.3;
constexpr double kPressLegCm = 0.4;
constexpr double kPressWheelCm = 0.15;

/**
 * A landing wheel on the ground with its leg still going down: the leg lifting the robot rather
 * than lowering the wheel. A leg that meets the ground at speed stalls, which shows; one creeping
 * down (at its reach, the chassis coming down to it) can lift the robot off its other wheels
 * instead, slowly enough never to stall. tick takes the wheel's height (world) and its leg's
 * (chassis frame, cm), both measured; true at the end of a kPressWindowSeconds window over which
 * the leg went down kPressLegCm or more and the wheel moved kPressWheelCm or less: the leg is to
 * stop there. A window in which the wheel moves more starts again from there.
 */
struct PressWatch {
  double seconds = -1.0;
  double wheel_z0 = 0.0;
  double leg_z0 = 0.0;

  bool tick(double wheel_z, double leg_z, double dt) {
    if (!is_finite(wheel_z) || !is_finite(leg_z)) {
      seconds = -1.0; // nothing to judge by: from the next on
      return false;
    }
    if (seconds < 0.0 || abs(wheel_z - wheel_z0) > kPressWheelCm) {
      seconds = 0.0;
      wheel_z0 = wheel_z;
      leg_z0 = leg_z;
      return false;
    }
    seconds += tick_seconds(dt);
    if (seconds < kPressWindowSeconds) {
      return false;
    }
    const bool pressing = leg_z0 - leg_z >= kPressLegCm;
    seconds = 0.0;
    wheel_z0 = wheel_z;
    leg_z0 = leg_z;
    return pressing;
  }
  void reset() { seconds = -1.0; }
};

/**
 * This long (s) with something not measured (no number, or one no robot has), and it faults: a
 * reading or two lost is ridden out, a sensor that has gone is not. Of the time since when all was
 * measured, this share is taken off again: nor is one that keeps losing them.
 */
constexpr double kUnmeasuredSeconds = 0.1;
constexpr double kUnmeasuredRecovery = 0.1;

/** What is not measured any more. */
struct ReadingWatch {
  /** How long (s) something was not measured, less some for when all was. */
  double seconds = 0.0;
  /** Something was lost, and that is not forgotten yet. */
  bool losing = false;

  /** lost: something that has to be measured was not, this time. FAULT or OK. */
  Verdict tick(bool lost, double dt) {
    if (!lost) {
      // (Forgotten slowly: a sensor that loses every few readings is not one to cross by either.)
      seconds = max(0.0, seconds - kUnmeasuredRecovery * tick_seconds(dt));
      losing = losing && seconds > 0.0;
      return Verdict::OK;
    }
    losing = true;
    // (However long the tick: three such are not ridden out, two are.)
    static_assert(2.0 * kUnknownTickSeconds < kUnmeasuredSeconds &&
                  kUnmeasuredSeconds < 3.0 * kUnknownTickSeconds);
    seconds += clamp(tick_seconds(dt), 1e-6, kUnknownTickSeconds);
    return seconds < kUnmeasuredSeconds ? Verdict::OK : Verdict::FAULT;
  }
  void reset() { *this = ReadingWatch(); }
};

/**
 * An action (a lift, a landing, bringing the base level) that takes longer than this many times
 * what it was to take, plus this (s), has gone wrong.
 */
constexpr double kActionTimeoutFactor = 3.0;
constexpr double kActionTimeoutExtraSeconds = 1.0;

/** spare_seconds: what it is given beside, once. */
constexpr bool is_overdue(double took_seconds, double planned_seconds, double spare_seconds = 0.0) {
  return is_over(took_seconds, kActionTimeoutFactor * planned_seconds + spare_seconds +
                                   kActionTimeoutExtraSeconds);
}

/**
 * The chassis this much faster (cm/s) than its command -- the command as the chassis can follow it
 * (kRunawayLagSeconds: the drive's lag and half the speed's measuring window) -- or rolling back
 * faster than kRollBackCmS, for this long (s), runs away: nothing on the ground drives it (on a
 * slope, with its driven wheels lifted).
 */
constexpr double kRunawayCmS = 15.0;
constexpr double kRollBackCmS = 5.0;
constexpr double kRunawaySeconds = 0.4;
constexpr double kRunawayLagSeconds = 0.3;
/** What the runaway watch found (runaway_step). */
enum class Runaway : std::uint8_t {
  NONE,
  /** kRunawayCmS faster than the command as the chassis can follow it. */
  AHEAD,
  /** Rolling back faster than kRollBackCmS. */
  BACK,
};
/**
 * One tick of the watch for a chassis that runs away: followed_cm_s (the command as the chassis can
 * follow it: through kRunawayLagSeconds) moved on towards command_cm_s, and seconds the time the
 * chassis has been running away -- measured_cm_s more than kRunawayCmS over followed_cm_s (where
 * ahead_armed), or rolling back faster than kRollBackCmS (where back_armed). Which of the two once
 * that has lasted more than kRunawaySeconds (rolling back first), else NONE. seconds starts again
 * from 0 on a tick with neither.
 *
 * Arm a way while nothing but the ground could take the chassis there: ahead, while its drive is to
 * hold it to the command; back, while it is told to stand or go forward (one told to go back does
 * roll back). Begin with followed_cm_s at the command, and seconds at 0.
 */
Runaway runaway_step(double &followed_cm_s, double &seconds, double command_cm_s,
                     double measured_cm_s, bool ahead_armed, bool back_armed, double dt);

} // namespace rammp::monitor
