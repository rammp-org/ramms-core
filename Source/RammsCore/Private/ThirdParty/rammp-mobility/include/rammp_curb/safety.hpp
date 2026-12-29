#pragma once

#include "rammp_monitor/terrain_check.hpp"
#include "rammp_monitor/watches.hpp"

/**
 * The per-wheel crossing's runtime checks: what the executor (rammp::curb:: Executor) watches every
 * tick once a crossing runs. The watches and what they say to do are rammp_monitor's; here is what
 * the executor does about it, and what it holds itself to beside them.
 *
 * Layering: speed caps first (slow down), holds second (brake and wait),
 * faults third (stop and hold), and refusals before starting.
 */
namespace rammp::curb {

using monitor::attitude_error_deg;
using monitor::AttitudeWatch;
using monitor::check_terrain;
using monitor::is_on_bump;
using monitor::is_overdue;
using monitor::kActionTimeoutExtraSeconds;
using monitor::kActionTimeoutFactor;
using monitor::kAttitudeFaultSeconds;
using monitor::kAttitudeReleaseDeg;
using monitor::kLegErrorFaultCm;
using monitor::kMarginFaultCm;
using monitor::kMarginReleaseCm;
using monitor::kNumProbes;
using monitor::kProbeAheadCm;
using monitor::kSwingFaultCm;
using monitor::kTerrainFaceBandCm;
using monitor::kTerrainSeenCm;
using monitor::kTerrainToleranceCm;
using monitor::LegWatch;
using monitor::MarginWatch;
using monitor::Persist;
using monitor::PressWatch;
using monitor::ReadingWatch;
using monitor::rim_gap;
using monitor::Runaway;
using monitor::runaway_step;
using monitor::SwingWatch;
using monitor::TerrainCheck;
using monitor::TerrainProbe;
using monitor::TerrainWatch;
using monitor::Verdict;

/**
 * A surface the traces find this far (cm) off its plane, before any wheel
 * has begun to cross, is re-fitted and the crossing re-planned on it.
 */
constexpr double kReplanTerrainCm = 1.0;

/** Off its planned attitude (Verdict::SLOW), it goes on at this share of the plan's speed. */
constexpr double kAttitudeSlowShare = 0.5;

/** The measured margin too small (Verdict::HOLD), it brakes at this share of Deceleration. */
constexpr double kMarginHoldDecelShare = 0.5;

/**
 * A landing wheel stopped above its surface by more than
 * landing_tolerance_cm for this long (s) faults.
 */
constexpr double kTouchdownFaultSeconds = 0.1;

/** An action taking this much (s) longer than planned is logged late. */
constexpr double kLateActionSeconds = 0.3;

/** The most (cm/s) a robot is taken to go: a speed over it was not measured. */
constexpr double kMostSpeedCmS = 1000.0;

/**
 * Re-plan triggers before any wheel has begun to cross: the heading turned this far (deg) from the
 * plan's, or a wheel's window this far (cm, of chassis travel) from where the plan has it. After
 * the crossing has begun a re-plan is not possible: the heading turned that far faults, the window
 * is logged (every trigger is on measured distances).
 */
constexpr double kReplanYawDeg = 4.0;
constexpr double kReplanWindowCm = 3.0;
/** Re-plan triggers fire at most once in this much travel (cm). */
constexpr double kReplanEveryCm = 10.0;

} // namespace rammp::curb
