#include "rammp_curb/planner.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <set>
#include <span>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rammp_curb/speed_law.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/clock.hpp"
#include "rammp_support/hash.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/scope.hpp"
#include "rammp_support/setting.hpp"
#include "rammp_support/small_vector.hpp"
#include "rammp_support/text.hpp"
#include "rammp_support/workers.hpp"

namespace rammp::curb {
namespace {
rammp::Setting<int>
    setting_plan_debug("Curb.PlanDebug", 0,
                       "1: the per-wheel planner adds one line per sample of the plan it keeps (or "
                       "refuses with), and the tilt search's failing samples, to its plan lines.");

bool plan_debug() { return setting_plan_debug.get() > 0; }

/** 2 or more: also the per-sample lines of each tilt candidate's last attempt that fails. */
bool plan_debug_attempts() { return setting_plan_debug.get() > 1; }

/**
 * 3 or more: also each offered plan's wheel timing and, about its first
 * failing sample, its samples.
 */
bool plan_debug_offers() { return setting_plan_debug.get() > 2; }

rammp::Setting<int> setting_tilt_at_speed(
    "Curb.TiltAtSpeedSamples", 0,
    "Development: how the least-tilt search takes the samples where the level plan at its own "
    "speeds finds no pose standing (at the floor speed one stands there): 0 (the default) joined "
    "to the tilt stretches like the floor's failures, searched with the floor's sets; 1 joined, "
    "searched with the sets the plan at its speeds has off the ground; 2 only widening a stretch "
    "of the floor's failures they lie within the merge distance of, never making or joining "
    "stretches.");

int tilt_at_speed_mode() { return clamp(setting_tilt_at_speed.get(), 0, 2); }

rammp::Setting<int> setting_tilt_picks(
    "Curb.TiltPicks", 0,
    "Development: which picks the tilt fallback's search tries for each stretch: 0 (the default) "
    "both, the ring's (the middle of the widest arc of a ring of inclination that keeps a pose) "
    "and the square's (the first tilt of a larger axis that does); 1 the ring's only; 2 the "
    "square's only. Kept for comparison.");

int tilt_picks_mode() { return clamp(setting_tilt_picks.get(), 0, 2); }

rammp::Setting<int> setting_max_tilt_plans(
    "Curb.MaxTiltPlans", 12,
    "The most tilted plans with stretches made larger the tilt fallback's search makes for one "
    "crossing (each costs tens to hundreds of milliseconds), the least inclined first; every "
    "candidate's least tilts are planned besides. 0 or less: no limit.");

int max_tilt_plans() {
  const int v = setting_max_tilt_plans.get();
  return v > 0 ? v : std::numeric_limits<int>::max();
}

rammp::Setting<float> setting_prefer_floor(
    "Curb.PreferFloor", 1.3f,
    "Development: over 0 (the default 1.3) the level search keeps trying the walking knots while "
    "its best level plan's floor is under this share of the floor speed, and of level plans keeps "
    "the one with the most floor up to that, then the widest corridor, then the most margin; 0 the "
    "first level plan found, as before. Kept for comparison.");

bool prefer_floor_on() { return setting_prefer_floor.get() > 0.0f; }

double prefer_floor_share() { return max(1.0, static_cast<double>(setting_prefer_floor.get())); }

rammp::Setting<int> setting_gentle_tilt(
    "Curb.GentleTilt", 1,
    "Development: 1 (the default) a tilted plan that verifies is made again with its easings at "
    "GentleTiltShare of TiltRateDegPerSec where its speeds give them the time, and kept so where "
    "it still verifies; 0 the whole rate always, as before. Kept for comparison.");

bool gentle_tilt_on() { return setting_gentle_tilt.get() != 0; }

rammp::Setting<int> setting_slow_before_tilt(
    "Curb.SlowBeforeTilt", 1,
    "Development: 1 (the default) a tilted plan whose samples fail at its own speeds is made again "
    "slower over them (never under the floor) before the tilt search makes its tilt larger; 0 not, "
    "as before. Kept for comparison.");

bool slow_before_tilt_on() { return setting_slow_before_tilt.get() != 0; }

rammp::Setting<float> setting_landing_approach(
    "Curb.LandingApproach", 0.3f,
    "The planned chassis height moves at only LandingHeightShare of BaseHeightSpeed from this long "
    "(s, 0.3 the default) before a wheel's planned touchdown (as it does from the touchdown until "
    "LandingSettleSeconds after it has taken load): a wheel set down while the chassis comes down "
    "at full speed touches down early, its leg having less to reach, and is then pushed into the "
    "ground. 0: from the touchdown, as before.");

double landing_approach_seconds() {
  return max(0.0, static_cast<double>(setting_landing_approach.get()));
}

rammp::Setting<float> setting_touchdown_band(
    "Curb.TouchdownBandCm", 1.0f,
    "A wheel being set down comes through this band (cm, 1 the default) over the ground at "
    "TouchdownSpeed itself, rather than closing on the ground faster until it is there (0, as "
    "before): the leg's height is a frame old when its command goes out, so a command closing at "
    "speed when the wheel meets the ground presses it in at once, and lifts the robot off its "
    "other wheels just as the rear ones are to come up. The planner times the landings with it.");

rammp::Setting<float> setting_planted_walk_share(
    "Curb.PlantedWalkFloorShare", 0.85f,
    "Of the level plans whose floor is at least this share of the fastest one's, the one whose "
    "centre wheels walk least on the ground is kept (walking them while they are lifted instead: a "
    "planted wheel walking fore/aft rolls at another speed than the robot, and lands or lifts "
    "walking); 1 keeps the plan the floor alone picks, as before.");

double planted_walk_floor_share() {
  return clamp(static_cast<double>(setting_planted_walk_share.get()), 0.0, 1.0);
}

rammp::Setting<int> setting_choreography(
    "Curb.Choreography", 1,
    "1 (the default): the level plan walks the centre wheels through the crossing -- forward "
    "(ChoreographyFrontCm from the chassis origin) while a front corner is off the ground, aft "
    "(ChoreographyRearCm) while a rear one is, to ChoreographyLiftCm to lift and "
    "ChoreographyLandCm to land -- and that plan is kept whenever it is level and its floor is at "
    "least PlantedWalkFloorShare of the no-walk plan's; 0: the centre wheels walk only where the "
    "plan cannot otherwise stand, as before.");
rammp::Setting<float> setting_choreography_front(
    "Curb.ChoreographyFrontCm", 12.0f,
    "Where the centre wheels stand (cm ahead of the chassis origin) while a front corner is off "
    "the ground: the support's front edge under the mass. Bounded by how far forward the centre "
    "legs reach with the chassis still inside its corner legs' corridor; tune per robot, on "
    "inputs recorded from it.");
rammp::Setting<float> setting_choreography_rear(
    "Curb.ChoreographyRearCm", -4.0f,
    "Where the centre wheels stand (cm ahead of the chassis origin, so negative is aft) while a "
    "rear corner is off the ground. Bounded by how far aft the centres can land with the rear legs "
    "still leaving the chassis a corridor; tune per robot, on inputs recorded from it.");
rammp::Setting<float> setting_choreography_lift(
    "Curb.ChoreographyLiftCm", 6.0f,
    "Where a centre wheel comes to lift (cm ahead of the chassis origin): best where its 5-bar "
    "lifts highest, usually where the drive stance holds it.");
rammp::Setting<float>
    setting_choreography_land("Curb.ChoreographyLandCm", 6.0f,
                              "Where a centre wheel lands (cm ahead of the chassis origin): "
                              "landing aft of where it lifts can cost the plan its floor.");

rammp::Setting<int> setting_choreography_rear_during_lift(
    "Curb.ChoreographyRearDuringLift", 0,
    "1: the centre wheels need stand at ChoreographyRearCm only once the rear corners are clear, "
    "walking aft from where they landed while the rears lift (the seat forward meanwhile): landed "
    "further forward, they leave the rears a longer run-up to the curb (a straight climb's floor "
    "18 -> 20-24 cm/s in replays). The stability check at every sample still bounds the walk. Off "
    "by default: in simulation it crossed no faster, and with landings disturbed the oblique dry "
    "runs held and tilted more. 0 (the default): at ChoreographyRearCm before a rear corner leaves "
    "the ground.");

rammp::Setting<int> setting_choreography_down(
    "Curb.ChoreographyDown", 1,
    "1 (the default): down a curb the choreography walks each centre wheel aft, to "
    "ChoreographyDownLiftCm, from as its own side's front corner begins to set down to where it "
    "lifts: it comes to the edge later, so the front's landing and its lift, which may not "
    "overlap, have more of the travel between them. It stands where it began while that front is "
    "up -- the front edge of what the robot stands on -- and lands, and stands for the rears' "
    "lift, where it began (a plan that does not stand so is not kept). 0: down a curb as up one "
    "(ChoreographyFrontCm .. ChoreographyRearCm).");
rammp::Setting<float> setting_choreography_down_lift(
    "Curb.ChoreographyDownLiftCm", -8.0f,
    "Down a curb (Curb.ChoreographyDown), where a centre wheel comes to lift: cm ahead of where it "
    "stood at the start, so negative is aft. Bounded by its 5-bar's reach and by the margin the "
    "robot keeps on it while its front sets down; tune per robot, on inputs recorded from it.");
rammp::Setting<int> setting_choreography_up(
    "Curb.ChoreographyUp", 1,
    "1 (the default): up a curb the choreography also tries the descent's walk -- each centre "
    "wheel where it began but for a walk aft, to ChoreographyUpLiftCm, from as its own side's "
    "front corner begins to set down on the top to where it lifts, so that it comes to the face "
    "later and the front's landing and its lift have more of the travel between them -- and keeps "
    "it only where it plans a faster floor than the plan kept so far (the climb's own choreography "
    "or none). Not tried with the centre hand-off (on by default for a robot whose seat shifts), "
    "whose own choreography is kept whenever it is level. 0: up a curb, only ChoreographyFrontCm "
    ".. ChoreographyRearCm, as before.");
rammp::Setting<float> setting_choreography_up_lift(
    "Curb.ChoreographyUpLiftCm", -6.0f,
    "Up a curb (Curb.ChoreographyUp), where a centre wheel comes to lift: cm ahead of where it "
    "stood at the start, so negative is aft. Bounded by its 5-bar's reach and by the margin the "
    "robot keeps on it while its front sets down; tune per robot, on inputs recorded from it.");

bool choreography_on() { return setting_choreography.get() != 0; }
bool choreography_down_on() { return setting_choreography_down.get() != 0; }
bool choreography_up_on() { return setting_choreography_up.get() != 0; }
double choreography_cm(const rammp::Setting<float> &var) { return static_cast<double>(var.get()); }
bool rear_during_lift_on() { return setting_choreography_rear_during_lift.get() != 0; }

rammp::Setting<int> setting_seat_path(
    "Curb.SeatPath", 1,
    "1 (the default): the plan's seat is the seat as it follows each instant's choice -- no faster "
    "than ShiftSpeedCmS at the planned speed, never ahead of the choice -- verified where it has "
    "got to, the speed slowed where a pose needs it further on. 0: each instant's own choice, the "
    "seat jumping where its home changes (the executor rate-limits it and its measured margin "
    "gates the lifts).");
bool seat_path_on() { return setting_seat_path.get() != 0; }

rammp::Setting<int> setting_seat_drive(
    "Curb.SeatDrive", 1,
    "1 (the default): with the seat's ForeSlowDownCmS set, the plan's seat shifts as the executor "
    "moves it (eased by ShiftAccelCmS2) and the crossing is timed with the drive slowed under each "
    "forward shift, as the executor runs it. The lifts that follow the fronts' landing then take "
    "less of the travel, and the landing itself -- which the seat cannot help, it waits for the "
    "fronts to carry -- is slowed less. 0: the plan times the crossing at its own speed and the "
    "drive slows under it unplanned.");
bool seat_drive_on() { return setting_seat_drive.get() != 0; }

rammp::Setting<int> setting_seat_choice(
    "Curb.SeatChoice", 1,
    "1 (the default): with Curb.SeatPath on, the level search weighs each level plan with its seat "
    "planned (and the drive under its shifts, Curb.SeatDrive): the floors it compares -- the "
    "choreography's against the no-walk plan's among them -- are the ones the crossing runs at, "
    "the rider's. 0: the floors before the seat is planned, the seat planned for the plan kept "
    "only, as before.");
bool seat_choice_on() { return setting_seat_choice.get() != 0; }

rammp::Setting<float> setting_max_aft_walk(
    "Curb.MaxAftWalkPerCm", 0.7f,
    "Development: without the centre hand-off, a planted centre wheel walks aft at most this much "
    "per cm of travel (0.7, the default: its ground speed stays at least 0.3 of the chassis'; 1: "
    "it may stand still on the ground while the chassis moves on over it). With the hand-off "
    "(Curb.ClimbCentreHandOff / DescentCentreHandOff, on by default for a robot whose seat shifts) "
    "1, this ignored. CenterShiftSpeed bounds the walk too.");

rammp::Setting<int> setting_climb_centre_hand_off(
    "Curb.ClimbCentreHandOff", 1,
    "1: up a curb, the centre wheels take over the balancing the seat does at the rear corners' "
    "lift -- each rear corner waits for its side's centre wheel to be down and loaded "
    "(Curb.SeatCornerWaitsForCentre), a landed centre wheel may stand still on the ground while "
    "the chassis moves on over it (walking aft 1 cm per cm of travel, Curb.MaxAftWalkPerCm), the "
    "choreography that walks the centre wheels aft for the rear lift is kept whenever it is level, "
    "the seat goes forward only as far as a pose needs (Curb.SeatLeastTravel), and a centre wheel "
    "down on the far level stands still on the ground until the rear corners have landed "
    "(Curb.CentreGroundHoldCm). 1 is the default; 0: the seat balances the rear lifts alone, as "
    "before. Down a curb: Curb.DescentCentreHandOff.");
bool climb_hand_off_on() { return setting_climb_centre_hand_off.get() != 0; }

rammp::Setting<int> setting_descent_centre_hand_off(
    "Curb.DescentCentreHandOff", 1,
    "1: down a curb, the hand-off as up one (Curb.ClimbCentreHandOff) -- a rear corner waits for "
    "its side's centre wheel to be down and loaded on the low level, a planted centre wheel may "
    "stand still on the ground while the chassis moves on over it, the seat goes forward only as "
    "far as a pose needs, and a centre wheel down on the low level stands still at the foot of the "
    "curb until the rear corners have come down (Curb.CentreGroundHoldCm), so that the support the "
    "rears come down onto reaches back to the curb and the seat need not carry the mass forward "
    "over the front corners. 1 is the default; 0: as before.");
bool descent_hand_off_on() { return setting_descent_centre_hand_off.get() != 0; }
/** The hand-off for this crossing's direction. */
bool hand_off_on(bool climb) { return climb ? climb_hand_off_on() : descent_hand_off_on(); }

rammp::Setting<float> setting_climb_walk_speed(
    "Curb.ClimbCentreWalkSpeedCmS", 45.0f,
    "With the centre hand-off (Curb.ClimbCentreHandOff up a curb, DescentCentreHandOff down one): "
    "the centre wheels walk at least this fast (cm/s; CenterShiftSpeed when that is more) -- for a "
    "landed wheel to stand still under the chassis at the crossing's speed.");
rammp::Setting<float> setting_climb_seat_reserve(
    "Curb.ClimbSeatReserveCm", 1.5f,
    "With the centre hand-off (up or down a curb): the seat, going forward only as far as a pose "
    "needs, is sent far enough for this much more margin (cm) than the planner otherwise asks of "
    "it -- for a centre wheel walked under load trailing its plan by a few centimetres as the rear "
    "corners lift.");
rammp::Setting<float> setting_climb_seat_lead(
    "Curb.ClimbSeatLeadSeconds", 0.4f,
    "With the centre hand-off (up or down a curb): once a wheel stands on the far side, a planned "
    "seat moving forward is sent for where the plan has it this much later (s) on top of the servo "
    "lag -- the seat goes forward no further than a pose needs, so it has no time to spare, and a "
    "robot running ahead of the plan's speed would leave it behind its lifts.");

rammp::Setting<float> setting_centre_ground_hold(
    "Curb.CentreGroundHoldCm", 30.0f,
    "With the centre hand-off (Curb.ClimbCentreHandOff up a curb, DescentCentreHandOff down one): "
    "the plan kept (level or tilted) has each centre wheel, from where Curb.CentreGroundHoldFrom "
    "has its stand begin (by default as it is set down, just past its window), stand still over "
    "the ground until the last rear corner has landed there -- the chassis moving on over it, the "
    "support on the level the robot goes to growing with the travel while the rear corners are up "
    "-- walking aft as far as its 5-bar reaches with the chassis a corridor, no further than keeps "
    "the robot standing with the seat at home, and at most this far (cm) behind where it began; "
    "kept where it plans level (or verifies, tilted) and no slower. 0: off, the walk as its knots "
    "have it.");
rammp::Setting<float> setting_centre_ground_hold_slack(
    "Curb.CentreGroundHoldSlackCm", 1.0f,
    "Development: with Curb.CentreGroundHoldCm, a centre wheel standing still on the far level "
    "walks aft no further than leaves the chassis this much corridor (cm) over MinCorridorCm (or "
    "the corridor the rest of the robot leaves, when that is less).");
rammp::Setting<float> setting_centre_ground_hold_land(
    "Curb.CentreGroundHoldLandCm", 0.0f,
    "Development: with Curb.CentreGroundHoldCm, the plan kept is also planned held with each "
    "centre wheel landing this much (cm) further forward and further aft than its knots have it, "
    "the fastest kept; 0 (the default): only where its knots have it.");
rammp::Setting<float> setting_centre_ground_hold_floor_share(
    "Curb.CentreGroundHoldFloorShare", 0.9f,
    "Development: with Curb.CentreGroundHoldCm, the plan kept is planned again with the centre "
    "wheels held on the ground and kept so where it is level and its floor is at least this share "
    "of the plan's.");
rammp::Setting<int> setting_centre_ground_hold_from(
    "Curb.CentreGroundHoldFrom", 2,
    "With Curb.CentreGroundHoldCm, where a centre wheel's stand on the far level begins. 2 (the "
    "default): as it is set down -- once it is Curb.CentreGroundHoldLandPadCm past the end of its "
    "window it is held still over the ground there, lowered straight down onto it, so that the "
    "support already reaches back there as the rear corner on its side lifts; 1: once it has "
    "touched down; 0: once it has taken load (as before).");
rammp::Setting<int> setting_centre_ground_hold_until_rear(
    "Curb.CentreGroundHoldUntilRear", 1,
    "Development: with Curb.CentreGroundHoldCm, 1 (the default): a held centre wheel walks no "
    "further forward again until the rear corner on its side has landed -- the support it gives "
    "there is what that rear comes down onto; 0: only as deep as the seat at home needs at each "
    "instant, home as soon as that is less.");
rammp::Setting<float> setting_centre_ground_hold_land_pad(
    "Curb.CentreGroundHoldLandPadCm", 2.0f,
    "With Curb.CentreGroundHoldFrom 2: how far past the end of its window (cm) a centre wheel "
    "being set down is held still over the ground.");
rammp::Setting<int> setting_rear_lift_at_centre_touchdown(
    "Curb.RearLiftAtCentreTouchdown", 0,
    "Development: with the centre hand-off, 1: a rear corner may begin its lift once its side's "
    "centre wheel has touched down rather than once it has taken load -- the touching wheel "
    "counted as carrying for that rear's lift, in the plan and at the executor once it is down on "
    "its surface. 0 (the default): it waits for the load. (On, up a tall curb the centre legs took "
    "the load all at once as the rears came up, and the base pitched past AttitudeFaultDeg.)");
rammp::Setting<int> setting_carried_centre_counts_down(
    "Curb.CarriedCentreCountsDown", 1,
    "With Curb.RearLiftAtCentreTouchdown: 1 (the default): a centre wheel carrying as it touches "
    "down counts as down for the tripod's reserve (HandOffTripodReserveCm) -- once the rear corner "
    "is up the robot stands on the same wheels as it would with that centre loaded. 0: it counts "
    "as off the ground there, and the rear's lift asks the reserve.");
rammp::Setting<int> setting_seat_aft_at_speed_up(
    "Curb.SeatAftAtSpeedUp", 1,
    "1 (the default): the plan shifts the seat aft no faster than the executor does "
    "(SeatSpec::aft_speed_up_cm_s, where set). 0: at shift_speed_cm_s either way, as before.");
rammp::Setting<float> setting_held_corner_lead_seconds(
    "Curb.HeldCornerLeadSeconds", 0.9f,
    "A corner the drive stance holds off the ground also stays up when its own lift would begin "
    "within this long (s, 0.9 the default) of the level-in's end at the speed the robot comes in "
    "at -- rolling in fast, a corner set down for the level-in and lifted again soon after had the "
    "robot brake for it. 0: within HeldCornerLeadCm of travel only (an eased lift, "
    "EaseLevelInPadCm). A re-plan that would hold a corner the other way from what the level-in "
    "did with it is not adopted (FExecutor::Adopt).");
/**
 * How far past the level-in's end (cm) a corner's lift may begin and the corner be held up from the
 * start for it, at the speed the robot comes in at (Curb.HeldCornerLeadSeconds).
 */
double held_corner_speed_lead_cm(double entry_speed_cm_s) {
  return max(0.0, entry_speed_cm_s) *
         max(0.0, static_cast<double>(setting_held_corner_lead_seconds.get()));
}
double centre_ground_hold_cm() {
  return max(0.0, static_cast<double>(setting_centre_ground_hold.get()));
}

rammp::Setting<int> setting_seat_corner_waits(
    "Curb.SeatCornerWaitsForCentre", 0,
    "Development: 1: up a curb, on a robot whose seat shifts, a rear corner wheel and the centre "
    "wheel on its side are still never off the ground together (the gait's own rule, kept for a "
    "robot without a seat): a rear corner's lift waits for its side's centre wheel to be down and "
    "loaded rather than the seat carrying the mass forward over the front corners alone. 0 (the "
    "default): the margin decides, the seat's shift included -- without the centre hand-off; with "
    "it (on by default for a robot whose seat shifts) the rear always waits, as 1.");

rammp::Setting<int> setting_seat_least_travel(
    "Curb.SeatLeastTravel", 0,
    "Development: 1: up a curb, the seat's home is the aft end of its reach throughout -- it goes "
    "forward only as far as a pose needs (Curb.SeatEnoughCm over MinStabilityMargin). 0 (the "
    "default): the forward end while some wheel stands across and others are still to come -- "
    "without the centre hand-off; with it (on by default) the aft end, as 1, both ways.");
bool seat_least_travel_on() { return setting_seat_least_travel.get() != 0; }

rammp::Setting<float>
    setting_seat_enough("Curb.SeatEnoughCm", 3.0f,
                        "Development: a pose whose margin is this much over MinStabilityMargin "
                        "needs the seat no further from its home (cm).");

rammp::Setting<int> setting_rise_early(
    "Curb.RiseEarly", 1,
    "1 (the default): the chassis rises to the height the crossing's lifts and landings need "
    "before the first lift, during the level-in on every wheel, and holds it until the last wheel "
    "has landed; 0: it rises as each lift needs it, as before.");

bool rise_early_on() { return setting_rise_early.get() != 0; }

rammp::Setting<int> setting_lower_early(
    "Curb.LowerEarly", 1,
    "1 (the default): down a curb the chassis lowers toward the height the crossing's landings "
    "need while its wheels are still on the top, before the first goes over the edge, rather than "
    "under each landing; 0: it lowers as each landing needs it (with Curb.RiseEarly as up a curb), "
    "as before.");

bool lower_early_on() { return setting_lower_early.get() != 0; }

rammp::Setting<int> setting_rise_from_stance(
    "Curb.RiseFromStance", 1,
    "1 (the default): the chassis leaves the drive stance's own height evenly from where the "
    "level-in begins -- up a curb to the level-in's target, from which the rise (Curb.RiseEarly) "
    "runs on as before; down a curb (Curb.LowerEarly) on one ramp to the crossing's height, each "
    "sample kept RiseSlackCm inside its corridor where it can. 0: the level-in steps the chassis "
    "to its target first.");

bool rise_from_stance_on() { return setting_rise_from_stance.get() != 0; }

rammp::Setting<float> setting_height_steady_seconds(
    "Curb.HeightSteadySeconds", 1.5f,
    "The planned chassis height does not give back a rise, or make up a dip, within this many "
    "seconds (the corridor of heights widens for a moment while a pair of wheels is in the air, "
    "and the path, drawn to its middle, rose under the lift and came back down before the landing: "
    "a bump for the rider): up a curb a rise is kept, held through a dip that short, and down a "
    "curb a lowering is, where the corridor and the rise's own ceilings allow; what is still given "
    "back that soon is levelled. 0: the path as it was.");

double height_steady_seconds() {
  return max(0.0, static_cast<double>(setting_height_steady_seconds.get()));
}

rammp::Setting<int> setting_walk_early(
    "Curb.WalkEarly", 1,
    "1 (the default): a centre wheel walks from one planned position to the next over the whole "
    "stretch between them, a gentle ramp while the robot drives; 0: it stays where it is and walks "
    "as late as it can, at CenterShiftSpeed.");

bool walk_early_on() { return setting_walk_early.get() != 0; }

rammp::Setting<float> setting_walk_smooth(
    "Curb.WalkSmoothCm", 0.0f,
    "The centre wheels' walks (knots) are also planned smoothly: averaged over this much travel "
    "(cm) either side, so their fore/aft speed changes over about twice that rather than at once "
    "(each kept over the plain walk unless its floor is under Curb.SmoothWalkFloorShare of it); 0 "
    "(the default) plans only the plain walks.");

rammp::Setting<float> setting_walk_hold(
    "Curb.WalkHoldCm", 0.0f,
    "A smooth centre wheel walk also stands still on the chassis this much travel (cm) either side "
    "of the wheel's lift-off and its landing (Curb.WalkHoldSpan says over what); 0 (the default) "
    "not: a smooth walk's wheel meets the ground at its walk's own speed, which its spin is "
    "matched to.");

rammp::Setting<int> setting_walk_hold_span(
    "Curb.WalkHoldSpan", 0,
    "Where a smooth walk's holds (Curb.WalkHoldCm) fall: 0 (the default) around the lift-off and "
    "landing timed at the cruise speed; 1 around them at any speed from the floor to the cruise.");

rammp::Setting<float>
    setting_smooth_walk_share("Curb.SmoothWalkFloorShare", 0.9f,
                              "A smooth centre wheel walk is kept over the plain one of the same "
                              "knots unless its floor is under this share of the plain one's.");

double walk_smooth_cm() { return max(0.0, static_cast<double>(setting_walk_smooth.get())); }

double walk_hold_cm() { return max(0.0, static_cast<double>(setting_walk_hold.get())); }

bool walk_hold_whole_span() { return setting_walk_hold_span.get() != 0; }

double smooth_walk_floor_share() {
  return clamp(static_cast<double>(setting_smooth_walk_share.get()), 0.0, 1.0);
}

rammp::Setting<float>
    setting_lift_height_share("Curb.LiftHeightShare", 0.0f,
                              "Development: while a wheel lifts (from where its lift begins until "
                              "it is clear) the planned chassis height moves at only this share of "
                              "BaseHeightSpeed; 0 (the default) at all of it, as before.");

double lift_height_share() {
  return clamp(static_cast<double>(setting_lift_height_share.get()), 0.0, 1.0);
}

rammp::Setting<float> setting_level_in_at_rest_share(
    "Curb.LevelInAtRestShare", 1.3f,
    "Development: over 0 (the default 1.3) a robot standing still whose level-in on the way would "
    "leave it under this share of the floor speed (its room too short for the level-in's time at "
    "that speed) levels in standing still instead, before it moves; 0 it levels in on the way, the "
    "plan's speed held at the floor there, as before. Kept for comparison.");

double level_in_at_rest_share() {
  return static_cast<double>(setting_level_in_at_rest_share.get());
}

/** A grid stopped early (plan_crossing): its summary begins so. */
const char *const kGridStoppedPrefix = "stopped: ";

rammp::Setting<float> setting_grid_budget(
    "Curb.GridBudget", 1.5f,
    "Development: over 0 (the default 1.5), on the move (and at rest, Curb.GridBudgetAtRest) the "
    "crossing's two grids stop the one whose work (instants evaluated) is over this share of the "
    "other's finished valid plan's and GridBudgetWork more, and a plan so over is not kept (the "
    "robot does not wait seconds for the slower grid); 0 no budget, both grids' plans compared "
    "whatever they cost. Kept for comparison.");

/** The CVar's share, or 0 for no budget. */
double grid_budget_share() {
  const double v = static_cast<double>(setting_grid_budget.get());
  return v > 0.0 ? max(1.0, v) : 0.0;
}

rammp::Setting<int> setting_grid_budget_work(
    "Curb.GridBudgetWork", 60000,
    "Development: with Curb.GridBudget, the instants a grid's work may run over that share of the "
    "other grid's finished plan's before it is over its budget on the move (60000, the default: a "
    "few hundred milliseconds' worth).");

rammp::Setting<int> setting_grid_budget_at_rest(
    "Curb.GridBudgetAtRest", 1,
    "1 (the default): Curb.GridBudget at rest too -- a grid whose work runs over its budget "
    "against the other grid's finished plan stops, and is not kept, as on the move: the robot held "
    "still while it plans waits no longer for the slower grid (one that searched on for seconds "
    "after the other had its plan). 0: on the move only, as before.");

rammp::Setting<int> setting_plan_work_budget(
    "Curb.PlanWorkBudget", 600000,
    "The most work (instants of the robot evaluated, the same for the same input: not wall time) "
    "one grid spends looking for a plan once no plan is level at its own speeds -- the slowed, "
    "tilted and planned-stop searches: past it the grid gives up and the crossing is refused, "
    "saying so, rather than the robot waiting at the curb while a hard curb's searches run out. "
    "The default sits well above what a crossing that plans needs. 0 or less: no budget.");
std::int64_t plan_work_budget() {
  return static_cast<std::int64_t>(setting_plan_work_budget.get());
}

rammp::Setting<int> setting_slow_tilt_when_none(
    "Curb.SlowTiltWhenNone", 1,
    "Development: 1 (the default) where the tilt search finds no tilt within MaxPlannedTiltDeg at "
    "the plans' speeds, it is run again with the plans made slower where they fail (never under "
    "the floor), up to the limit, before the planned stops; 0 only where it found one (for a tilt "
    "a degree less), as before. Kept for comparison.");

bool slow_tilt_when_none_on() { return setting_slow_tilt_when_none.get() != 0; }

rammp::Setting<float>
    setting_anchor_phase("Curb.AnchorPhase", 0.0f,
                         "Development: with Curb.AnchorGrid, the edge falls this share of a sample "
                         "(0..1) past a sample rather than on one.");

rammp::Setting<int>
    setting_anchor_grid("Curb.AnchorGrid", 2,
                        "Development: 2 (the default) the crossing is planned twice, side by side, "
                        "its samples laid on the terrain with the edge on a sample and half a "
                        "sample past one (the plan's origin moved back along the heading), and the "
                        "better plan kept; 1 once, the edge on a sample (Curb.AnchorPhase past "
                        "it); 0 from wherever the robot stands, as before. Kept for comparison.");

rammp::Setting<int> setting_plan_forks(
    "Curb.PlanForks", 8,
    "How many candidate plans the planner makes at once, side by side (each on a fork of the "
    "planner that reads its memos): the level search's walks, the tilt search's least tilts over "
    "its candidates and its tilted plans ahead of the one it needs, the ground holds -- each taken "
    "in the order one at a time takes them, so the plan is the same, only sooner, wherever no work "
    "budget decides (PlanWorkBudget, the slowed tilt search's, the grid budget): the work counted "
    "-- the plans taken, a fork reading the memos as they were when it was made -- is not one at a "
    "time's, though it is the same from run to run. 1 (or 0): one at a time, as before.");

int plan_forks() { return clamp(setting_plan_forks.get(), 1, 32); }

rammp::Setting<int> setting_centre_search_walk(
    "Curb.CentreSearchWalk", 1,
    "1 (the default): the search over the centre wheels' paths (the search plan, a tilted plan's "
    "paths) keeps each centre wheel where the drive stance has it until the level-in begins -- the "
    "executor walks none before -- and of paths equally good walks the gentlest (no more in one "
    "stretch than it must); and, on a plan with the search's paths, the executor walks the centre "
    "wheels through the level-in to where the plan has them as it is done (the search weighs none "
    "of their poses before there), its ramp sized for that walk. 0: walked from the start, ties to "
    "the first path found, the level-in's walk to the plan's fore/aft a servo lag ahead, as "
    "before.");

} // namespace

double touchdown_band_cm() { return max(0.0, static_cast<double>(setting_touchdown_band.get())); }

// --- small pure helpers ------------------------------------------------------------

/**
 * The seat's fore/aft is chosen every this many cm across its reach, and a pose whose margin is
 * this much over the requirement needs no more: nearer the zero pose wins among those.
 */
constexpr double kSeatStepCm = 2.0;
/**
 * Curb.ClimbCentreHandOff keeps its centre-walk plan only where it stands within
 * kHandOffNearMarginCm of min_stability_margin, wheels up, over no more than
 * kHandOffNearMarginExtraCm of travel beyond the plan it replaces.
 */
constexpr double kHandOffNearMarginCm = 2.0;
constexpr double kHandOffTripodReserveCm = 3.0;
constexpr double kHandOffNearMarginExtraCm = 6.0;
/**
 * A held plan that does not plan level for its corridor is made again with the hold this much
 * shallower than where it stood (cm), up to this many plans in all; the deepest it stood over this
 * many samples before the failure counts.
 */
constexpr double kGroundHoldBackOffCm = 3.0;
constexpr int kGroundHoldTries = 3;
constexpr int kGroundHoldLookBackSamples = 3;

bool centre_search_walk_on() { return setting_centre_search_walk.get() != 0; }

bool centre_hand_off_on(bool climb, const RobotModel &model) {
  // (The hand-off is the seat's balancing taken over: a robot whose seat
  // does not shift crosses as before.)
  return hand_off_on(climb) && model.seat.shifts();
}

bool rear_lift_at_centre_touchdown_on(bool climb, const RobotModel &model) {
  return centre_hand_off_on(climb, model) && setting_rear_lift_at_centre_touchdown.get() != 0;
}

void carry_touching_centres(const PlanModel &m, InstantQuery &q, std::uint32_t carry) {
  for (int c = 0; carry != 0 && c < m.num_legs(); ++c) {
    const std::uint32_t bit = 1u << c;
    if (!(carry & bit) || !m.is_centre(c) || !(q.airborne & bit)) {
      continue;
    }
    bool rear_up = false;
    for (int r = 0; r < m.num_legs(); ++r) {
      rear_up |= m.axle(r) == Axle::REAR && m.side(r) == m.side(c) && ((q.airborne >> r) & 1u);
    }
    if (rear_up) {
      q.airborne &= ~bit;
      q.touching &= ~bit;
      q.on_far |= bit;
      q.carried |= bit;
    }
  }
}

double climb_centre_walk_speed_cm_s() {
  return max(0.0, static_cast<double>(setting_climb_walk_speed.get()));
}

double climb_seat_lead_seconds() {
  return max(0.0, static_cast<double>(setting_climb_seat_lead.get()));
}

double max_aft_walk_per_cm_now(bool climb, const RobotModel &model) {
  if (centre_hand_off_on(climb, model)) {
    return 1.0;
  }
  return clamp(static_cast<double>(setting_max_aft_walk.get()), 0.0, 1.0);
}

bool is_forbidden_set(const RobotModel &model, std::uint32_t airborne, bool climb) {
  // With a seat the crossing shifts, the margin decides what may be up together: a set the gait
  // never lifted at once stands if the seat's shift keeps the centre of mass inside the wheels left
  // down -- unless a rear corner is to wait for its side's centre wheel all the same: with the
  // centre hand-off (on by default), either way, or up a curb with Curb.SeatCornerWaitsForCentre.
  const bool seat = model.seat.shifts();
  if (seat && !hand_off_on(climb) && (!climb || setting_seat_corner_waits.get() == 0)) {
    return false;
  }
  int front_up = 0, rear_up = 0, centre_up = 0;
  for (int side = 0; side < 2; ++side) {
    bool corner = false, centre = false;
    for (int i = 0; i < count(model.legs); ++i) {
      const ModelLeg &l = model.legs[i];
      if ((l.y > 0.0 ? 1 : 0) != side || !((airborne >> i) & 1u)) {
        continue;
      }
      if (l.axle == Axle::CENTER) {
        centre = true;
      } else if (!seat || l.axle == Axle::REAR) {
        corner = true;
      }
    }
    if (corner && centre) {
      return true;
    }
  }
  if (seat) {
    return false;
  }
  for (int i = 0; i < count(model.legs); ++i) {
    if ((airborne >> i) & 1u) {
      const Axle a = model.legs[i].axle;
      front_up += a == Axle::FRONT;
      rear_up += a == Axle::REAR;
      centre_up += a == Axle::CENTER;
    }
  }
  return centre_up > 0 && (front_up >= 2 || rear_up >= 2);
}

double trapezoid_seconds(double distance_cm, double speed_cm_s, double accel_cm_s2) {
  const double d = abs(distance_cm);
  if (d <= 0.0) {
    return 0.0;
  }
  const double v = max(speed_cm_s, 1e-3);
  const double a = max(accel_cm_s2, 1e-3);
  return d >= v * v / a ? d / v + v / a : 2.0 * sqrt(d / a);
}

double trapezoid_at(double seconds, double distance_cm, double speed_cm_s, double accel_cm_s2) {
  const double d = abs(distance_cm);
  const double total = trapezoid_seconds(d, speed_cm_s, accel_cm_s2);
  if (seconds <= 0.0 || d <= 0.0) {
    return 0.0;
  }
  if (seconds >= total) {
    return d;
  }
  const double v = max(speed_cm_s, 1e-3);
  const double a = max(accel_cm_s2, 1e-3);
  double ramp = v / a;
  if (d < v * v / a) {
    ramp = 0.5 * total; // a triangle
  }
  if (seconds < ramp) {
    return 0.5 * a * seconds * seconds;
  }
  if (seconds > total - ramp) {
    const double left = total - seconds;
    return d - 0.5 * a * left * left;
  }
  return 0.5 * a * ramp * ramp + v * (seconds - ramp);
}

double s_curve_seconds(double delta, double rate, double accel) {
  return trapezoid_seconds(delta, rate, accel);
}

double s_curve_share(double t, double delta, double rate, double accel) {
  const double d = abs(delta);
  return d <= 0.0 ? 1.0 : trapezoid_at(t, d, rate, accel) / d;
}

void steady_path(std::span<const double> path, std::span<const double> seconds, double window,
                 bool rises_kept, std::span<const Vec2d> limits, std::vector<double> &out) {
  const int n = count(path);
  out.resize(n);
  for (int k = 0; k < n; ++k) {
    out[k] = path[k];
  }
  if (window <= 0.0 || n < 3 || count(seconds) != n) {
    return;
  }
  // Each sample gets the most any stretch of Window seconds through it holds at the least: a height
  // the path keeps for that long somewhere around the sample stays, one it only passes through on
  // the way up and back is cut to the higher of its two sides. (Sign -1: the same on the path
  // upside down, which fills the dips.) The stretches are the shortest of Window from every sample
  // on, and the shortest of it up to every sample: with samples of uneven length (the robot
  // speeding up, a stop) the ones taken forward alone end on no sample of a run of short ones, and
  // a path that only fell was pulled down early there.
  std::vector<double> in, level;
  auto cut = [&](double sign) {
    in.resize(n);
    for (int k = 0; k < n; ++k) {
      in[k] = sign * out[k];
    }
    level.assign(n, -std::numeric_limits<double>::max());
    auto keep = [&](int a, int b, double least) {
      for (int c = a; c <= b; ++c) {
        level[c] = max(level[c], least);
      }
    };
    // (A stretch the path's start or its end cuts short counts as whole.)
    double acc = 0.0, least = std::numeric_limits<double>::max();
    for (int b = 0; b < n; ++b) {
      acc = 0.0;
      least = std::numeric_limits<double>::max();
      int a = b;
      for (; a >= 0; --a) {
        least = min(least, in[a]);
        acc += max(0.0, seconds[a]);
        if (acc >= window - 1e-9) {
          break;
        }
      }
      keep(max(a, 0), b, least);
    }
    for (int a = 0; a < n; ++a) {
      acc = 0.0;
      least = std::numeric_limits<double>::max();
      int b = a;
      for (; b < n; ++b) {
        least = min(least, in[b]);
        acc += max(0.0, seconds[b]);
        if (acc >= window - 1e-9) {
          break;
        }
      }
      keep(a, min(b, n - 1), least);
    }
    for (int k = 0; k < n; ++k) {
      out[k] = sign * level[k];
      if (count(limits) == n) {
        out[k] = clamp(out[k], limits[k].x(), max(limits[k].x(), limits[k].y()));
      }
    }
  };
  cut(rises_kept ? -1.0 : 1.0);
  cut(rises_kept ? 1.0 : -1.0);
}

bool tilt_profile(std::span<const double> sample_seconds, std::span<const double> sample_s,
                  std::span<const TiltHold> holds, double rate, double accel,
                  std::vector<Vec2d> &out_tilt, std::vector<TiltGap> *out_tight,
                  std::span<const std::uint8_t> tight_modes) {
  const int n = count(sample_seconds);
  out_tilt.assign(n, Vec2d{});
  if (out_tight) {
    out_tight->clear();
  }
  if (n == 0) {
    return true;
  }
  rate = max(rate, 1e-3);
  accel = max(accel, 1e-3);
  std::vector<TiltHold> sorted(holds.begin(), holds.end());
  std::stable_sort(sorted.begin(), sorted.end(),
                   [](const TiltHold &a, const TiltHold &b) { return a.first < b.first; });
  auto at = [&](int k) { return sample_seconds[clamp(k, 0, n - 1)]; };
  auto s_at = [&](int k) { return has(sample_s, k) ? sample_s[k] : static_cast<double>(k); };
  auto sc = [&](double d) { return s_curve_seconds(abs(d), rate, accel); };
  auto share = [&](double tau, double d) {
    return tau <= 0.0 ? 0.0 : s_curve_share(tau, d, rate, accel);
  };
  bool fits = true;
  std::vector<Vec2d> &v = out_tilt;
  for (const TiltHold &h : sorted) {
    for (int k = max(0, h.first); k <= min(n - 1, h.last); ++k) {
      v[k] = h.tilt;
    }
  }
  // The transitions: from level into the first hold, between holds, out of the last back to level.
  // Each is (from sample E at tilt A to sample S at tilt B), one S-curve along the straight way
  // from A to B -- pitch and roll together, so (the inclination's level sets being convex) the base
  // never leans further on the way than the more inclined of A and B -- timed by the whole turn, so
  // that the base turns (pitch and roll together) no faster than Rate nor its turn rate changes
  // faster than Accel; level at either end of the plan is free to begin or end anywhere.
  for (int h = 0; h <= count(sorted); ++h) {
    const bool first = h == 0;
    const bool last = h == count(sorted);
    const int e = first ? 0 : min(n - 1, sorted[h - 1].last);
    const int s = last ? n - 1 : clamp(sorted[h].first, 0, n - 1);
    const Vec2d a = first ? Vec2d{} : sorted[h - 1].tilt;
    const Vec2d b = last ? Vec2d{} : sorted[h].tilt;
    if (first && last) {
      break;
    }
    const double te = at(e), ts = at(s);
    const double g = ts - te;
    const double da = length(a), db = length(b), dab = length(b - a);
    const double ta = sc(da), tb = sc(db), tab = sc(dab);
    auto tight = [&]() {
      fits = false;
      if (out_tight) {
        TiltGap gap;
        gap.first = e;
        gap.last = s;
        gap.hold = h - 1;
        gap.need_seconds = tab;
        gap.cap_cm_s =
            tab > 0.0 ? max(0.0, s_at(s) - s_at(e)) / tab : std::numeric_limits<double>::max();
        // One gap per pair of holds: the tighter.
        for (TiltGap &old : *out_tight) {
          if (old.first == gap.first && old.last == gap.last) {
            if (gap.cap_cm_s < old.cap_cm_s) {
              old = gap;
            }
            return;
          }
        }
        out_tight->push_back(gap);
      }
    };
    if (first) {
      // Eased in from level, ending as the hold begins (or, with too
      // little time from the start, from the start, into the hold).
      double t_end = ts;
      if (tb > ts - at(0) + 1e-9) {
        tight();
        t_end = at(0) + tb;
      }
      for (int k = 0; k < n && at(k) < t_end; ++k) {
        v[k] = b * (1.0 - share(t_end - at(k), db));
      }
      continue;
    }
    if (last) {
      // Eased out to level from where the last hold ends (or, with too
      // little time to the end, so as to be level there).
      double t_begin = te;
      if (ta > at(n - 1) - te + 1e-9) {
        tight();
        t_begin = at(n - 1) - ta;
      }
      for (int k = n - 1; k >= 0 && at(k) > t_begin; --k) {
        v[k] = a * (1.0 - share(at(k) - t_begin, da));
      }
      continue;
    }
    if (a == b && ((a == Vec2d{}) || s <= e + 1 || g < ta + tb - 1e-9)) {
      // The same tilt either side and no time to level between: held.
      for (int k = e + 1; k < s; ++k) {
        v[k] = a;
      }
      continue;
    }
    if (s > e && g >= ta + tb - 1e-9) {
      // Back to level after the one and out again before the other.
      for (int k = e + 1; k < s; ++k) {
        v[k] = a * (1.0 - share(at(k) - te, da)) + b * (1.0 - share(ts - at(k), db));
      }
      continue;
    }
    // Straight from one to the other: out of the more inclined early, into the more inclined late;
    // centred where they lean apart. With too little time between them, centred on the gap and
    // running into the holds either side (they are shortened, not the easing hurried; whether their
    // samples stand so is the plan's verification's to say).
    double t0 = te;
    if (dot(a, b) < 0.0) {
      t0 = te + 0.5 * max(0.0, g - tab);
    } else if (db > da) {
      t0 = ts - tab;
    }
    // (Holds that touch or overlap have no time between them at all:
    // the easing is centred where they meet.)
    int ka = min(e + 1, s), kb = max(s - 1, e);
    if (tab > g + 1e-9) {
      tight();
      // Centred on the gap, or ending as the later hold begins (into
      // the earlier), or beginning as the earlier ends (into the later).
      const std::uint8_t mode = has(tight_modes, h) ? tight_modes[h] : 0;
      t0 = mode == 1 ? ts - tab : (mode == 2 ? te : 0.5 * (te + ts) - 0.5 * tab);
      while (ka > 0 && at(ka - 1) > t0) {
        --ka;
      }
      while (kb < n - 1 && at(kb + 1) < t0 + tab) {
        ++kb;
      }
    }
    for (int k = ka; k <= kb; ++k) {
      v[k] = a + (b - a) * share(at(k) - t0, dab);
    }
  }
  return fits;
}

std::vector<Vec2d> tilt_candidates(double t, double grid) {
  std::vector<Vec2d> out;
  if (t <= 0.0) {
    return out;
  }
  grid = max(grid, 1e-3);
  // A quarter of the ring in Quarter steps of azimuth, about Grid apart along it; each step from
  // the nearest axis taken on all eight sides (along pitch and along roll, both signs of each), the
  // axes first.
  const int quarter = max(1, ceil_to_int(0.5 * std::numbers::pi * t / grid - 1e-9));
  const double step = 0.5 * std::numbers::pi / quarter;
  const double tan_t = tan(deg_to_rad(t));
  for (int j = 0; j <= quarter / 2; ++j) {
    const double big = j == 0 ? t : rad_to_deg(atan(tan_t * cos(j * step)));
    // (On the diagonal the two are one number: a sine and a cosine of 45 deg
    // need not be, to the bit, and then the ring has four tilts twice.)
    const double little =
        j == 0 ? 0.0 : (2 * j == quarter ? big : rad_to_deg(atan(tan_t * sin(j * step))));
    const Vec2d ring[8] = {Vec2d(big, little),  Vec2d(-big, little), Vec2d(little, big),
                           Vec2d(little, -big), Vec2d(big, -little), Vec2d(-big, -little),
                           Vec2d(-little, big), Vec2d(-little, -big)};
    for (const Vec2d &d : ring) {
      add_unique(out, d);
    }
  }
  return out;
}

Vec2d tilt_at_inclination(const Vec2d &direction, double incline_deg) {
  const Vec2d tangents(tan(deg_to_rad(direction.x())), tan(deg_to_rad(direction.y())));
  const double steepness = length(tangents);
  if (steepness < 1e-12 || incline_deg <= 0.0) {
    return Vec2d{};
  }
  const double tan_i = tan(deg_to_rad(incline_deg));
  return Vec2d(rad_to_deg(atan(tan_i * tangents.x() / steepness)),
               rad_to_deg(atan(tan_i * tangents.y() / steepness)));
}

bool least_inclination_at(double t, double grid, const std::function<bool(const Vec2d &)> &stands,
                          Vec2d &out) {
  const std::vector<Vec2d> ring = tilt_candidates(t, grid);
  const int n = count(ring);
  if (n == 0) {
    return false;
  }
  // Every tilt of the ring, in order round it (by the way it leans).
  std::vector<int> round;
  round.resize(n);
  for (int i = 0; i < n; ++i) {
    round[i] = i;
  }
  auto azimuth = [&](int i) {
    return atan2(tan(deg_to_rad(ring[i].y())), tan(deg_to_rad(ring[i].x())));
  };
  std::stable_sort(round.begin(), round.end(),
                   [&](int a, int b) { return azimuth(a) < azimuth(b); });
  std::vector<std::uint8_t> ok;
  ok.assign(n, 0);
  int num_ok = 0;
  for (int j = 0; j < n; ++j) {
    ok[j] = stands(ring[round[j]]) ? 1 : 0;
    num_ok += ok[j];
  }
  if (num_ok == 0) {
    return false;
  }
  // The one furthest round the ring from a tilt that does not stand: the middle of the widest arc
  // that stands (ties: the first in tilt_candidates' order; all standing: the first).
  int best = kNone, best_gap = -1;
  for (int j = 0; j < n; ++j) {
    if (!ok[j]) {
      continue;
    }
    int gap = n;
    if (num_ok < n) {
      int left = 1, right = 1;
      while (ok[(j - left + n) % n]) {
        ++left;
      }
      while (ok[(j + right) % n]) {
        ++right;
      }
      gap = min(left, right);
    }
    if (gap > best_gap || (gap == best_gap && round[j] < round[best])) {
      best = j;
      best_gap = gap;
    }
  }
  out = ring[round[best]];
  return true;
}

std::vector<Vec2d> square_candidates(double t, double grid) {
  std::vector<Vec2d> out;
  if (t <= 0.0) {
    return out;
  }
  grid = max(grid, 1e-3);
  const int steps = floor_to_int(t / grid + 1e-9);
  for (int j = 0; j <= steps; ++j) {
    const double u = min(j * grid, t);
    const Vec2d square[8] = {Vec2d(t, u),  Vec2d(-t, u),  Vec2d(u, t),  Vec2d(u, -t),
                             Vec2d(t, -u), Vec2d(-t, -u), Vec2d(-u, t), Vec2d(-u, -t)};
    for (const Vec2d &d : square) {
      add_unique(out, d);
    }
  }
  return out;
}

double pick_size(TiltPick pick, const Vec2d &tilt) {
  return pick == TiltPick::SQUARE ? max(abs(tilt.x()), abs(tilt.y()))
                                  : inclination_deg(tilt.x(), tilt.y());
}

Vec2d scaled_tilt(TiltPick pick, const Vec2d &tilt, double size) {
  if (pick == TiltPick::RING) {
    return tilt_at_inclination(tilt, size);
  }
  const double now = pick_size(pick, tilt);
  return now > 1e-12 && size > 0.0 ? tilt * (size / now) : Vec2d{};
}

bool pick_tilt_at(TiltPick pick, double size, double grid, double max_tilt,
                  const std::function<bool(const Vec2d &)> &stands, Vec2d &out) {
  if (size <= 0.0) {
    return false;
  }
  if (pick == TiltPick::RING) {
    return size <= max_tilt + 1e-9 && least_inclination_at(size, grid, stands, out);
  }
  for (const Vec2d &d : square_candidates(size, grid)) {
    if (inclination_deg(d.x(), d.y()) <= max_tilt + 1e-9 && stands(d)) {
      out = d;
      return true;
    }
  }
  return false;
}

bool pick_least_tilt(TiltPick pick, double grid, double max_tilt,
                     const std::function<bool(const Vec2d &)> &stands, Vec2d &out) {
  grid = max(grid, 1e-3);
  // Sizes up to max_tilt: a ring's is its inclination, and a square of a
  // larger axis over max_tilt inclines the base more than that everywhere.
  const int num = floor_to_int(max_tilt / grid + 1e-9);
  for (int n = 1; n <= num; ++n) {
    if (pick_tilt_at(pick, n * grid, grid, max_tilt, stands, out)) {
      return true;
    }
  }
  return false;
}

double tilt_step(double size, double step) {
  step = max(step, 1e-3);
  return ceil(size / step - 1e-6) * step;
}

void sort_tilt_tries(std::vector<TiltTry> &tries, double step) {
  std::stable_sort(tries.begin(), tries.end(), [step](const TiltTry &a, const TiltTry &b) {
    const double sa = tilt_step(a.size, step), sb = tilt_step(b.size, step);
    if (abs(sa - sb) > 1e-9) {
      return sa < sb;
    }
    if ((a.more > 0.0) != (b.more > 0.0)) {
      return a.more <= 0.0;
    }
    if (a.candidate != b.candidate) {
      return a.candidate < b.candidate;
    }
    return a.more != b.more ? a.more < b.more : a.way < b.way;
  });
}

TiltSearchResult search_tilts(std::span<const TiltSearchCandidate> candidates, double max_tilt,
                              double grid, std::span<const double> steps, int max_plans,
                              const std::function<bool(int, int, const Vec2d &)> &stands,
                              const std::function<bool(const TiltTry &, std::vector<int> &)> &plan,
                              int ahead,
                              const std::function<void(std::span<const TiltTry>)> &prefetch) {
  TiltSearchResult result;
  auto size_of = [](std::span<const Vec2d> tilts) {
    double most = 0.0;
    for (const Vec2d &t : tilts) {
      most = max(most, inclination_deg(t.x(), t.y()));
    }
    return most;
  };
  auto cut = [&](double incl) {
    result.cut_deg = result.cut_deg < 0.0 ? incl : min(result.cut_deg, incl);
  };
  std::vector<TiltTry> queue;
  for (int c = 0; c < count(candidates); ++c) {
    TiltTry Try;
    Try.candidate = c;
    Try.tilts = candidates[c].tilts;
    Try.size = size_of(Try.tilts);
    if (count(Try.tilts) == 0) {
      continue;
    }
    if (Try.size > max_tilt + 1e-9) {
      cut(Try.size);
      continue;
    }
    queue.push_back(std::move(Try));
  }
  sort_tilt_tries(queue, kTiltOrderDeg);
  // The plans made: whose candidate plan, which tilts, and what their
  // failure was about.
  struct Made {
    int base = 0;
    std::vector<Vec2d> tilts;
    std::vector<int> failing;
  };
  std::vector<Made> made;
  auto same = [](std::span<const Vec2d> a, std::span<const Vec2d> b) {
    if (count(a) != count(b)) {
      return false;
    }
    for (int i = 0; i < count(a); ++i) {
      if (!nearly_equal(a[i], b[i], 1e-9)) {
        return false;
      }
    }
    return true;
  };
  while (count(queue) > 0) {
    TiltTry Try = queue[0];
    queue.erase(queue.begin());
    const TiltSearchCandidate &c = candidates[Try.candidate];
    // (A tilt set already planned on the same candidate plan -- two picks or ways agreeing -- is
    // not planned again; a least tilt's escalations still join, from that plan's failure.)
    const int at =
        index_of(made, [&](const Made &m) { return m.base == c.base && same(m.tilts, Try.tilts); });
    const Made *done = at == kNone ? nullptr : &made[at];
    std::vector<int> failing;
    if (done) {
      failing = done->failing;
    } else {
      // Every candidate's least tilts are planned; of the larger ones, at most max_plans (the least
      // inclined: what is left untried is the most inclined, and no candidate's least tilt).
      if (Try.more > 0.0) {
        if (result.larger_plans >= max_plans) {
          result.capped = true;
          continue;
        }
        ++result.larger_plans;
      }
      ++result.plans;
      // (Once a plan has failed: the first is made alone -- it is often the
      // one taken, and tries made beside it are waited for.)
      if (prefetch && ahead > 1 && result.plans > 1) {
        // It and the tries queued after it that would be planned, in order: none already planned or
        // a twin of one before it, the larger ones within max_plans.
        std::vector<TiltTry> next;
        next.push_back(Try);
        int larger = result.larger_plans;
        for (const TiltTry &q : queue) {
          if (count(next) >= ahead) {
            break;
          }
          const int b = candidates[q.candidate].base;
          auto twin = [&](int other_base, std::span<const Vec2d> tilts) {
            return other_base == b && same(tilts, q.tilts);
          };
          if (any_of(made, [&](const Made &m) { return twin(m.base, m.tilts); }) ||
              any_of(next, [&](const TiltTry &x) {
                return twin(candidates[x.candidate].base, x.tilts);
              })) {
            continue;
          }
          if (q.more > 0.0) {
            if (larger >= max_plans) {
              continue;
            }
            ++larger;
          }
          next.push_back(q);
        }
        prefetch(next);
      }
      if (plan(Try, failing)) {
        result.found = true;
        result.planned = std::move(Try);
        return result;
      }
      made.push_back({c.base, Try.tilts, failing});
    }
    if (Try.more > 0.0) {
      continue;
    }
    // A candidate's least tilts did not verify: the stretches its plan
    // failed about, each step larger, join the tries.
    for (const double more : steps) {
      for (int way = 0; way < 2 && more > 0.0; ++way) {
        TiltTry larger;
        larger.candidate = Try.candidate;
        larger.more = more;
        larger.way = way;
        larger.tilts = c.tilts;
        for (const int r : failing) {
          if (!has(c.tilts, r)) {
            continue;
          }
          const double size = pick_size(c.pick, c.tilts[r]) + more;
          Vec2d to = scaled_tilt(c.pick, c.tilts[r], size);
          Vec2d picked;
          if (way == 0 &&
              pick_tilt_at(
                  c.pick, size, grid, max_tilt,
                  [&](const Vec2d &d) { return stands(Try.candidate, r, d); }, picked)) {
            to = picked;
          }
          const double incl = inclination_deg(to.x(), to.y());
          if (incl > max_tilt + 1e-9) {
            cut(incl);
            continue;
          }
          larger.tilts[r] = to;
          larger.larger.push_back(r);
        }
        if (count(larger.larger) == 0) {
          continue;
        }
        larger.size = size_of(larger.tilts);
        queue.push_back(std::move(larger));
      }
    }
    sort_tilt_tries(queue, kTiltOrderDeg);
  }
  return result;
}

void keep_off_window(double radius_cm, double tyre_width_cm, const Vec2d &roll_direction,
                     const Vec2d &edge_normal, bool climb, const Tuning &tuning, double &out_up,
                     double &out_down, double &out_eps, double &out_lambda) {
  const Vec2d f = unit(roll_direction);
  const Vec2d a(-f.y(), f.x());
  out_lambda = 0.5 * max(0.0, tyre_width_cm) * abs(dot(a, edge_normal));
  out_eps = radius_cm * abs(dot(f, edge_normal)) + out_lambda;
  if (climb) {
    out_up = -tuning.face_margin - out_eps;
    out_down = tuning.landing_overlap + out_lambda;
  } else {
    out_up = -tuning.edge_margin - out_lambda;
    out_down = tuning.drop_clearance + out_eps;
  }
}

// --- the per-instant model --------------------------------------------------------------

namespace {
constexpr double kColumnStepCm = 1.0;
constexpr double kColumnFromCm = -40.0;
constexpr int kNumColumns = 81;

Vec2d xy_of(const Vec3d &v) { return Vec2d(v.x(), v.y()); }
} // namespace

PlanModel::PlanModel(const PlannerInput &in)
    : model_(in.model)
    , terrain_(in.terrain)
    , tuning_(in.tuning)
    , margin_accel_(max(static_cast<double>(in.tuning.acceleration), in.margin_acceleration))
    , margin_decel_(max(static_cast<double>(in.tuning.deceleration), in.margin_deceleration)) {
  heading_ = unit(in.heading);
  if (nearly_zero(heading_)) {
    heading_ = Vec2d(1.0, 0.0);
  }
  // +Y is the robot's right.
  right_ = Vec2d(-heading_.y(), heading_.x());
  origin_ = in.origin;
  cos_approach_ = max(1e-3, dot(heading_, terrain_.edge_normal));
  climb_ = terrain_.step_height_cm >= 0.0f;
  dilation_ = climb_ ? tuning_.face_margin : tuning_.edge_margin;
  hand_off_ = centre_hand_off_on(climb_, model_);
  seat_least_travel_ = seat_least_travel_on() && climb_;
  seat_enough_over_cm_ = max(0.0, static_cast<double>(setting_seat_enough.get()));
  hand_off_seat_reserve_cm_ =
      hand_off_ ? max(0.0, static_cast<double>(setting_climb_seat_reserve.get())) : 0.0;
  level_.x = Vec3d(heading_.x(), heading_.y(), 0.0);
  level_.y = Vec3d(right_.x(), right_.y(), 0.0);
  level_.z = Vec3d(0.0, 0.0, 1.0);
  const int n = min(count(model_.legs), count(in.legs));
  legs_.resize(n);
  for (int i = 0; i < n; ++i) {
    const ModelLeg &ml = model_.legs[i];
    const PlannerLeg &pl = in.legs[i];
    Leg &l = legs_[i];
    l.five_bar = ml.kind == LegKind::FIVE_BAR;
    l.axle = ml.axle;
    l.y = ml.y;
    l.radius = ml.radius_cm;
    l.contact = ml.contact_width_cm;
    l.tyre = pl.tyre_width_cm;
    l.preload = pl.preload_cm;
    l.roll_local = unit(ml.roll_direction);
    l.roll_world = unit((heading_ * l.roll_local.x() + right_ * l.roll_local.y()));
    if (l.five_bar) {
      l.grid_x0 = kColumnFromCm;
      l.grid_dx = kColumnStepCm;
      l.columns.resize(kNumColumns);
      for (int c = 0; c < kNumColumns; ++c) {
        l.columns[c] = pl.grid.is_valid()
                           ? pl.grid.height_range_at(kColumnFromCm + c * kColumnStepCm)
                           : Vec2d(1.0, 0.0);
      }
    } else {
      l.table = &ml.four_bar;
      l.table_range = ml.four_bar.height_range();
    }
    for (int far_side = 0; far_side < 2; ++far_side) {
      l.level_offset[far_side] = contact_offset(i, level_, far_side != 0);
    }
  }
}

PlanModel::Axes PlanModel::axes(double pitch_deg, double roll_deg) const {
  if (pitch_deg == 0.0 && roll_deg == 0.0) {
    return level_;
  }
  const ChassisFrame f =
      chassis_frame_from(Vec3d(heading_.x(), heading_.y(), 0.0), deg_to_rad(pitch_deg),
                         deg_to_rad(roll_deg), Vec3d{}, Vec3d{});
  Axes a;
  a.x = f.x;
  a.y = f.y;
  a.z = f.z;
  return a;
}

Vec3d PlanModel::contact_offset(int leg, const Axes &a, bool far_side) const {
  const Leg &l = legs_[leg];
  const Vec2d &f = l.roll_local;
  // The axle square to the roll direction in the chassis, tilted with it.
  const Vec3d axle = a.x * (-f.y()) + a.y * f.x();
  return wheel_contact(Vec3d{}, axle, (far_side ? terrain_.far_side : terrain_.near_side).gradient,
                       l.radius, l.contact);
}

double PlanModel::distance_past(int leg, double s, double x) const {
  return terrain_.distance_past_edge(wheel_xy(leg, s, x));
}

double PlanModel::travel_at(int leg, double d, double x) const {
  return (d - distance_past(leg, 0.0, x)) / cos_approach_;
}

Vec2d PlanModel::wheel_xy(int leg, double s, double x) const {
  return origin_at(s) + heading_ * x + right_ * legs_[leg].y;
}

double PlanModel::clearance_z(int leg, const Vec2d &xy) const {
  const Leg &l = legs_[leg];
  return tuning_.swing_clearance +
         clearance_height(terrain_, xy, l.roll_world, l.radius, l.tyre, dilation_);
}

double PlanModel::support_z(int leg, const Vec2d &xy, bool far_side) const {
  const Leg &l = legs_[leg];
  const Vec3d &off = l.level_offset[far_side ? 1 : 0];
  const Plane &p = far_side ? terrain_.far_side : terrain_.near_side;
  return p.height_at(xy + xy_of(off)) - off.z() - l.preload;
}

double PlanModel::contact_centre_z(int leg, const Vec2d &xy, bool far_side, double pitch_deg,
                                   double roll_deg) const {
  const Leg &l = legs_[leg];
  const Vec3d off = (pitch_deg == 0.0 && roll_deg == 0.0)
                        ? l.level_offset[far_side ? 1 : 0]
                        : contact_offset(leg, axes(pitch_deg, roll_deg), far_side);
  const Plane &p = far_side ? terrain_.far_side : terrain_.near_side;
  return p.height_at(xy + xy_of(off)) - off.z();
}

double PlanModel::corner_x(int leg, double z) const {
  const Leg &l = legs_[leg];
  return l.table ? l.table->x_at(z) : 0.0;
}

double PlanModel::corner_crank(int leg, double z) const {
  const Leg &l = legs_[leg];
  return l.table ? l.table->crank_at(z) : 0.0;
}

double PlanModel::leg_z_on_surface(int leg, double s, double x, double b, double pitch_deg,
                                   double roll_deg, bool far_side) const {
  const Leg &l = legs_[leg];
  const Axes a = axes(pitch_deg, roll_deg);
  const Vec2d x_y0 = origin_at(s) + xy_of(a.x * x + a.y * l.y);
  const Vec3d off =
      (a.z.z() == 1.0) ? l.level_offset[far_side ? 1 : 0] : contact_offset(leg, a, far_side);
  const Plane &p = far_side ? terrain_.far_side : terrain_.near_side;
  const double k =
      p.height_at(x_y0 + xy_of(off)) - l.preload - a.x.z() * x - a.y.z() * l.y - off.z();
  const double dd = a.z.z() - (p.gradient.x() * a.z.x() + p.gradient.y() * a.z.y());
  return (k - b) / dd;
}

double PlanModel::leg_z_for_world_z(int leg, double x, double world_z, double b, double pitch_deg,
                                    double roll_deg) const {
  const Axes a = axes(pitch_deg, roll_deg);
  return (world_z - b - a.x.z() * x - a.y.z() * legs_[leg].y) / a.z.z();
}

Vec3d PlanModel::wheel_centre(int leg, double s, double x, double z, double b, double pitch_deg,
                              double roll_deg) const {
  const Axes a = axes(pitch_deg, roll_deg);
  const Vec2d o = origin_at(s);
  return Vec3d(o.x(), o.y(), b) + a.x * x + a.y * legs_[leg].y + a.z * z;
}

double PlanModel::pose_margin_at(std::span<const Vec2d> leg_xz, std::uint32_t support,
                                 std::uint32_t on_far, double s, double b, double pitch_deg,
                                 double roll_deg, bool dynamic) const {
  const Axes a = axes(pitch_deg, roll_deg);
  const Vec2d o = origin_at(s);
  const Vec3d o3(o.x(), o.y(), b);
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<Vec2d, kMaxPlanLegs> contacts;
  double ground = 0.0;
  for (int i = 0; i < count(legs_); ++i) {
    const Vec2d p = has(leg_xz, i) ? leg_xz[i] : Vec2d{};
    xz.push_back(p);
    if ((support >> i) & 1u) {
      const bool far_side = (on_far >> i) & 1u;
      const Vec3d off = (a.z.z() == 1.0) ? legs_[i].level_offset[far_side ? 1 : 0]
                                         : contact_offset(i, a, far_side);
      const Vec3d c = o3 + a.x * p.x() + a.y * legs_[i].y + a.z * p.y() + off;
      contacts.push_back(xy_of(c));
      ground += c.z();
    }
  }
  Vec2d seat_pivot;
  double seat_pitch = 0.0;
  seat_at(pitch_deg, kFreeSeatX, support, on_far, 0u, xz, contacts, ground, a, o3, seat_pivot,
          seat_pitch);
  const Vec3d com = model_.seat.has ? model_.center_of_mass_at(xz, seat_pivot, seat_pitch)
                                    : model_.center_of_mass_at(xz);
  const Vec3d w = o3 + a.x * com.x() + a.y * com.y() + a.z * com.z();
  if (count(contacts) < 3) {
    return count(contacts) == 0 ? -1e9 : hull_margin(contacts, xy_of(w));
  }
  if (!dynamic) {
    return hull_margin(contacts, xy_of(w));
  }
  return dynamic_margin(contacts, xy_of(w), w.z() - ground / count(contacts), heading_,
                        margin_accel_, margin_decel_);
}

double PlanModel::margin_for(const Vec3d &com, std::span<const Vec2d> contacts, double ground,
                             const Axes &a, const Vec3d &o3) const {
  return margin_for(com, SupportHull(contacts), count(contacts), ground, a, o3);
}

double PlanModel::margin_for(const Vec3d &com, const SupportHull &hull, int num_contacts,
                             double ground, const Axes &a, const Vec3d &o3) const {
  const Vec3d w = o3 + a.x * com.x() + a.y * com.y() + a.z * com.z();
  if (num_contacts < 3) {
    return num_contacts == 0 ? -1e9 : hull.margin(xy_of(w));
  }
  return dynamic_margin(hull, xy_of(w), w.z() - ground / num_contacts, heading_, margin_accel_,
                        margin_decel_);
}

void PlanModel::seat_at(double pitch_deg, double seat_x, std::uint32_t support,
                        std::uint32_t on_far, std::uint32_t touching, std::span<const Vec2d> leg_xz,
                        std::span<const Vec2d> contacts, double ground, const Axes &a,
                        const Vec3d &o3, Vec2d &out_pivot, double &out_pitch_rad, Vec2d *out_band,
                        std::uint32_t counts_down) const {
  if (out_band) {
    *out_band = Vec2d(1.0, 0.0);
  }
  const ModelSeat &seat = model_.seat;
  out_pivot = seat.zero_pivot;
  out_pitch_rad = 0.0;
  if (!seat.has) {
    return;
  }
  // The rider kept level against the base's pitch, as far as the platform
  // turns.
  if (seat.tilts) {
    out_pitch_rad = clamp(-deg_to_rad(pitch_deg), -seat.max_pitch_rad, seat.max_pitch_rad);
  }
  if (!seat.shifts()) {
    return;
  }
  const Vec2d &r = seat.x_range;
  out_pivot[1] = seat.height_cm;
  if (!is_seat_free(seat_x)) {
    out_pivot[0] = clamp(seat_x, r.x(), r.y());
    return;
  }
  // Free: the fore/aft, every kSeatStepCm across the reach, that keeps the pose best -- its margin
  // counts up to Curb.SeatEnoughCm over the requirement, no further -- and nearest home among
  // equals. Home follows the crossing: until a wheel stands on the far side, the aft end of the
  // reach, the rider's mass carried over the rear four wheels while the fronts go over; once some
  // wheel stands across with others still to come, the forward end, the mass carried over the far
  // contacts as soon as there are any, so that the lifts still to come begin with margin to spare
  // rather than wait for it; with every wheel across, the aft end again: the stance the robot
  // drives in outdoors carries the seat back and raised, the mass over the rear four, and the drive
  // mode handed back to lifts the front corners -- with the mass still forward that hand-back
  // tipped the robot onto them. (Descending the same: the mass over the wheels still on the high
  // side while the fronts go down, over the fronts once they stand below.) A wheel landing but not
  // yet loaded (Touching) is not across: the seat stays forward for the last axle until it carries,
  // not sent back as its touchdown is planned.
  const std::uint32_t legs6 = count(legs_) >= 32 ? ~0u : (1u << count(legs_)) - 1u;
  const std::uint32_t across = support & on_far & ~touching;
  const bool some_across = across != 0 && (legs6 & ~across) != 0;
  const double home = (some_across && !(seat_least_travel_ || hand_off_)) ? r.y() : r.x();
  // The margin the planner asks of this pose (Planner::req_for): with the
  // hand-off, a tripod's reserve over min_stability_margin.
  int down = 0;
  for (int i = 0; i < count(legs_); ++i) {
    down += ((support & (~touching | counts_down)) >> i) & 1u;
  }
  const double required =
      tuning_.min_stability_margin + (hand_off_ && down <= 3 ? kHandOffTripodReserveCm : 0.0);
  const double enough = required + seat_enough_over_cm_ + hand_off_seat_reserve_cm_;
  double best_x = home, best_score = -1e18;
  // Every fore/aft tried and its margin, for the band. (The support's hull built once; the centre
  // of mass affine in the seat's fore/aft: the seat's mechanism and its rider move with it.)
  SmallVector<Vec2d, 64> tried;
  const SupportHull hull(contacts);
  const Vec3d com_home =
      model_.center_of_mass_at(leg_xz, Vec2d(home, out_pivot.y()), out_pitch_rad);
  const double per_cm =
      model_.mass_kg > 0.0 ? (seat.mechanism_mass_kg + seat.payload_mass_kg) / model_.mass_kg : 0.0;
  auto Try = [&](double x) {
    const double margin = margin_for(com_home + Vec3d(per_cm * (x - home), 0.0, 0.0), hull,
                                     count(contacts), ground, a, o3);
    const double score = min(margin, enough);
    if (out_band) {
      tried.push_back(Vec2d(x, margin));
    }
    if (score > best_score + 1e-9 ||
        (abs(score - best_score) <= 1e-9 && abs(x - home) < abs(best_x - home))) {
      best_score = score;
      best_x = x;
    }
  };
  Try(home);
  for (double x = home + kSeatStepCm; x <= r.y() + 1e-9; x += kSeatStepCm) {
    Try(x);
  }
  for (double x = home - kSeatStepCm; x >= r.x() - 1e-9; x -= kSeatStepCm) {
    Try(x);
  }
  out_pivot[0] = best_x;
  if (out_band) {
    // The run of fore/afts about the choice that keep the requirement.
    sort(tried, [](const Vec2d &l, const Vec2d &rt) { return l.x() < rt.x(); });
    const int at = index_of(tried, [best_x](const Vec2d &e) { return abs(e.x() - best_x) < 1e-9; });
    const double need = required - 1e-9;
    if (at != kNone && tried[at].y() >= need) {
      int lo = at, hi = at;
      while (lo > 0 && tried[lo - 1].y() >= need) {
        --lo;
      }
      while (hi < count(tried) - 1 && tried[hi + 1].y() >= need) {
        ++hi;
      }
      *out_band = Vec2d(tried[lo].x(), tried[hi].x());
    }
  }
}

Vec2d PlanModel::reach(int leg, double x) const {
  const Leg &l = legs_[leg];
  if (!l.five_bar) {
    return l.table_range;
  }
  const int c = round_to_int((x - l.grid_x0) / l.grid_dx);
  return has(l.columns, c) ? l.columns[c] : Vec2d(1.0, 0.0);
}

Vec2d PlanModel::planted_band(int leg, const InstantQuery &q, double x) const {
  // As Evaluate takes a leg on the ground.
  const Leg &l = legs_[leg];
  const Vec2d reach2 = reach(leg, x);
  const double m = tuning_.leg_range_margin;
  const double z_lo = reach2.x() + m, z_hi = reach2.y() - m;
  if (reach2.x() > reach2.y() || z_lo > z_hi) {
    return Vec2d(1.0, 0.0);
  }
  const Axes a = axes(q.pitch_deg, q.roll_deg);
  const Vec2d o = origin_at(q.s);
  const bool far_side = ((q.on_far >> leg) & 1u) || ((q.touching >> leg) & 1u);
  const Vec2d x_y0 = o + xy_of(a.x * x + a.y * l.y);
  const Vec3d &off =
      (a.z.z() == 1.0) ? l.level_offset[far_side ? 1 : 0] : contact_offset(leg, a, far_side);
  const Plane &p = far_side ? terrain_.far_side : terrain_.near_side;
  const double k =
      p.height_at(x_y0 + xy_of(off)) - l.preload - a.x.z() * x - a.y.z() * l.y - off.z();
  const double dd = a.z.z() - (p.gradient.x() * a.z.x() + p.gradient.y() * a.z.y());
  return Vec2d(k - dd * z_hi, k - dd * z_lo);
}

double PlanModel::belly(const Axes &a, const Vec2d &o) const {
  const Vec2d h = model_.belly_half_extent;
  const double u = model_.belly_underside_cm;
  const Vec2d corners[4] = {Vec2d(h.x(), h.y()), Vec2d(-h.x(), h.y()), Vec2d(-h.x(), -h.y()),
                            Vec2d(h.x(), -h.y())};
  Vec2d xy[4];
  double dz[4];
  double d[4];
  for (int c = 0; c < 4; ++c) {
    const Vec3d p = a.x * corners[c].x() + a.y * corners[c].y() + a.z * u;
    xy[c] = o + xy_of(p);
    dz[c] = p.z();
    d[c] = terrain_.distance_past_edge(xy[c]);
  }
  double floor = -std::numeric_limits<double>::max();
  auto need = [&](const Vec2d &, double offset_z, double surface) {
    floor = max(floor, surface + tuning_.chassis_clearance - offset_z);
  };
  for (int c = 0; c < 4; ++c) {
    need(xy[c], dz[c],
         d[c] >= 0.0 ? terrain_.far_side.height_at(xy[c]) : terrain_.near_side.height_at(xy[c]));
    const int n = (c + 1) % 4;
    if ((d[c] < 0.0) != (d[n] < 0.0)) {
      // Where this side of the plate crosses the edge: under it, both
      // surfaces meet (the higher one counts).
      const double t = d[c] / (d[c] - d[n]);
      const Vec2d p = xy[c] + (xy[n] - xy[c]) * t;
      const double oz = dz[c] + (dz[n] - dz[c]) * t;
      need(p, oz, max(terrain_.near_side.height_at(p), terrain_.far_side.height_at(p)));
    }
  }
  return floor;
}

InstantResult PlanModel::evaluate(const InstantQuery &q, double b_guess, bool at_guess,
                                  int skip_leg) const {
  InstantResult r;
  const Axes a = axes(q.pitch_deg, q.roll_deg);
  const Vec2d o = origin_at(q.s);
  const double m = tuning_.leg_range_margin;
  r.lo = belly(a, o);
  r.lo_leg = -1;
  r.hi = std::numeric_limits<double>::max();
  r.hi_leg = -2;
  for (int i = 0; i < count(legs_); ++i) {
    if (i == skip_leg) {
      continue;
    }
    const Leg &l = legs_[i];
    // A leg touching down stands on its far surface as a support leg does,
    // though it carries nothing yet.
    const bool touch = (q.touching >> i) & 1u;
    const bool up = ((q.airborne >> i) & 1u) && !touch;
    const bool far_side = ((q.on_far >> i) & 1u) || touch;
    double x = l.five_bar ? q.x[i] : corner_x(i, 0.5 * (l.table_range.x() + l.table_range.y()));
    // (A 5-bar's own column at its fore/aft: its table range is a corner's.)
    double z = l.five_bar ? 0.5 * (reach(i, x).x() + reach(i, x).y())
                          : 0.5 * (l.table_range.x() + l.table_range.y());
    double lo = -std::numeric_limits<double>::max(), hi = std::numeric_limits<double>::max();
    // (Where a support wheel touches against its centre: the leg, the
    // attitude and the surface's alone, the same every pass.)
    const Vec3d &off =
        up ? Vec3d{}
           : ((a.z.z() == 1.0) ? l.level_offset[far_side ? 1 : 0] : contact_offset(i, a, far_side));
    for (int pass = 0; pass < 3; ++pass) {
      const Vec2d reach2 = reach(i, x);
      if (reach2.x() > reach2.y()) {
        // Out of reach: no corridor at all (not one up to the top).
        lo = std::numeric_limits<double>::max();
        hi = -std::numeric_limits<double>::max();
        break;
      }
      const double z_lo = reach2.x() + m, z_hi = reach2.y() - m;
      const Vec2d x_y0 = o + xy_of(a.x * x + a.y * l.y);
      if (!up) {
        const Plane &p = far_side ? terrain_.far_side : terrain_.near_side;
        const double k =
            p.height_at(x_y0 + xy_of(off)) - l.preload - a.x.z() * x - a.y.z() * l.y - off.z();
        const double dd = a.z.z() - (p.gradient.x() * a.z.x() + p.gradient.y() * a.z.y());
        lo = k - dd * z_hi;
        hi = k - dd * z_lo;
        z = (k - b_guess) / dd;
      } else {
        const double need = clearance_z(i, x_y0 + xy_of(a.z * z));
        lo = need - a.x.z() * x - a.y.z() * l.y - a.z.z() * z_hi;
        hi = std::numeric_limits<double>::max();
        z = max((need - b_guess - a.x.z() * x - a.y.z() * l.y) / a.z.z(), z_lo);
      }
      if (l.five_bar) {
        // Its fore/aft is given; lifted and tilted, once more with the Z
        // just found (the profile under the wheel moves with it).
        if (!up || a.z.z() == 1.0 || pass > 0) {
          break;
        }
        continue;
      }
      x = corner_x(i, clamp(z, l.table_range.x(), l.table_range.y()));
    }
    if (lo > r.lo) {
      r.lo = lo;
      r.lo_leg = i;
    }
    if (hi < r.hi) {
      r.hi = hi;
      r.hi_leg = i;
    }
  }
  const double b = at_guess || r.lo > r.hi || r.lo >= std::numeric_limits<double>::max()
                       ? b_guess
                       : 0.5 * (r.lo + min(r.hi, r.lo + 60.0));
  pose_at(q, b, r);
  return r;
}

void PlanModel::pose_at(const InstantQuery &q, double b, InstantResult &r) const {
  const Axes a = axes(q.pitch_deg, q.roll_deg);
  const Vec2d o = origin_at(q.s);
  const Vec3d o3(o.x(), o.y(), b);
  const double m = tuning_.leg_range_margin;
  r.b = b;
  r.reach = true;
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<Vec2d, kMaxPlanLegs> contacts;
  double ground = 0.0;
  for (int i = 0; i < count(legs_); ++i) {
    const Leg &l = legs_[i];
    const bool touch = (q.touching >> i) & 1u;
    const bool up = ((q.airborne >> i) & 1u) && !touch;
    const bool far_side = ((q.on_far >> i) & 1u) || touch;
    double x = l.five_bar ? q.x[i] : corner_x(i, 0.5 * (l.table_range.x() + l.table_range.y()));
    double z = l.five_bar ? 0.5 * (reach(i, x).x() + reach(i, x).y()) : 0.0;
    bool ok = true;
    // (As Evaluate: the same every pass.)
    const Vec3d off =
        up ? Vec3d{}
           : ((a.z.z() == 1.0) ? l.level_offset[far_side ? 1 : 0] : contact_offset(i, a, far_side));
    for (int pass = 0; pass < 3; ++pass) {
      const Vec2d reach2 = reach(i, x);
      const double z_lo = reach2.x() + m, z_hi = reach2.y() - m;
      const Vec2d x_y0 = o + xy_of(a.x * x + a.y * l.y);
      if (!up) {
        const Plane &p = far_side ? terrain_.far_side : terrain_.near_side;
        const double k =
            p.height_at(x_y0 + xy_of(off)) - l.preload - a.x.z() * x - a.y.z() * l.y - off.z();
        const double dd = a.z.z() - (p.gradient.x() * a.z.x() + p.gradient.y() * a.z.y());
        z = (k - b) / dd;
        ok = reach2.x() <= reach2.y() && z >= z_lo - 1e-9 && z <= z_hi + 1e-9;
      } else {
        const double need = clearance_z(i, x_y0 + xy_of(a.z * z));
        const double want = (need - b - a.x.z() * x - a.y.z() * l.y) / a.z.z();
        ok = reach2.x() <= reach2.y() && want <= z_hi + 1e-9;
        z = max(want, z_lo);
      }
      if (l.five_bar) {
        // (As Evaluate: lifted and tilted, once more.)
        if (!up || a.z.z() == 1.0 || pass > 0) {
          break;
        }
        continue;
      }
      x = corner_x(i, clamp(z, l.table_range.x(), l.table_range.y()));
    }
    r.reach = r.reach && ok;
    r.leg_x[i] = x;
    r.leg_z[i] = z;
    xz.push_back(Vec2d(x, z));
    if (!up && !touch) // one touching down carries nothing yet
    {
      const Vec3d c = o3 + a.x * x + a.y * l.y + a.z * z + off;
      contacts.push_back(xy_of(c));
      ground += c.z();
    }
  }
  r.support = count(contacts);
  Vec2d seat_pivot;
  double seat_pitch = 0.0;
  seat_at(q.pitch_deg, q.seat_x, ~q.airborne | q.touching, q.on_far | q.touching,
          q.touching | q.carried, xz, contacts, ground, a, o3, seat_pivot, seat_pitch, &r.seat_band,
          setting_carried_centre_counts_down.get() != 0 ? q.carried : 0u);
  r.seat_x = seat_pivot.x();
  r.seat_pitch_rad = seat_pitch;
  const Vec3d com = model_.seat.has ? model_.center_of_mass_at(xz, seat_pivot, seat_pitch)
                                    : model_.center_of_mass_at(xz);
  const Vec3d w = o3 + a.x * com.x() + a.y * com.y() + a.z * com.z();
  if (count(contacts) < 3) {
    r.margin = r.static_margin = count(contacts) == 0 ? -1e9 : hull_margin(contacts, xy_of(w));
    return;
  }
  const double h = w.z() - ground / count(contacts);
  const SupportHull hull(contacts);
  r.static_margin = hull.margin(xy_of(w));
  r.margin = dynamic_margin(hull, xy_of(w), h, heading_, margin_accel_, margin_decel_);
}

// --- the planner -------------------------------------------------------------------------

namespace {
/** The search checks every this many samples; the plan is verified at every one. */
constexpr int kSearchEvery = 2;
/**
 * Rising early, the chassis keeps this much (cm) under a corridor's top
 * where the corridor allows; lowering early, over its floor.
 */
constexpr double kRiseSlackCm = 2.0;
/**
 * The grid search over the centre wheels' paths: stages this far apart (cm), fore/aft steps (cm),
 * and the stretch of the chassis (cm, x) it lets them stand in -- with where they began always on
 * the grid.
 */
constexpr double kDpStageCm = 4.0;
constexpr double kDpStepCm = 2.0;
/**
 * The search over both centre wheels' pairs keeps each within this (cm) of where it stands as the
 * stretch begins, and spans this much travel (cm) either side of a stretch that fails.
 */
constexpr double kJointSpanCm = 16.0;
/**
 * The search over one wheel's path keeps it within this (cm) of where
 * it began (and its reach).
 */
constexpr double kCentreSpanCm = 20.0;
constexpr double kJointPadCm = 24.0;
/**
 * The slowest speed (cm/s) taken for timing between samples; a planned
 * stop's dwell (its re-pose, at rest) is timed apart.
 */
constexpr double kMinTimingSpeed = 0.5;
/**
 * A planned stop's re-pose is checked at this many poses between where
 * the robot arrives and where it leaves.
 */
constexpr int kDwellPoseSteps = 8;
/** The level-in's poses are checked at this many points along it. */
constexpr int kLevelInPoseSteps = 4;
/** The servo lag model's step (s). */
constexpr double kSimDt = 0.01;
/**
 * A lifted wheel need only be within this of its clearance profile (cm): the profile keeps
 * swing_clearance, and a first-order lag never quite arrives.
 */
constexpr double kProfileToleranceCm = 0.25;
/** A swing leg's command looks this far ahead (s) along its profile. */
constexpr double kSwingLookSeconds = 0.3;
/**
 * The margin is looked for at this many chassis heights across a
 * corridor when its middle has too little.
 */
constexpr int kMarginProbes = 6;
/** A centre wheel holding a knot holds it this far (cm) beyond the stretch that needs it. */
constexpr double kEventPadCm = 1.0;
/**
 * An early walk home (Curb.WalkEarly) is made over this much
 * travel (cm) at most after the last planned position.
 */
constexpr double kWalkHomeCm = 30.0;
/** An eased lift (lift_ease_seconds) rises no slower than this (cm/s). */
constexpr double kMinEasedLiftSpeed = 8.0;
/**
 * The planner refuses a heading whose cosine to the edge's normal is
 * under this (80 deg off square).
 */
constexpr double kMinApproachCos = 0.17;
/**
 * ...and begins no nearer the level-in's end than this (cm of travel):
 * the executor brakes the level-in short of the first lift.
 */
constexpr double kEaseLevelInPadCm = 10.0;

/**
 * A centre wheel's path (samples sample_cm apart) averaged over +-half_cm. Where the path keeps to
 * a bound, a rate or a hold over a whole window, so does the average there. Toward its ends the
 * window narrows evenly, so the first and last samples stay where they are.
 */
std::vector<double> smooth_centre_path(const std::vector<double> &path, double half_cm,
                                       double sample_cm) {
  const int half = round_to_int(half_cm / max(1e-3, sample_cm));
  if (half <= 0 || count(path) == 0) {
    return path;
  }
  const int n = count(path);
  std::vector<double> sum, out;
  sum.resize(n + 1);
  sum[0] = 0.0;
  for (int k = 0; k < n; ++k) {
    sum[k + 1] = sum[k] + path[k];
  }
  out.resize(n);
  for (int k = 0; k < n; ++k) {
    const int h = min(half, min(k, n - 1 - k));
    out[k] = (sum[k + h + 1] - sum[k - h]) / (2 * h + 1);
  }
  return out;
}
/** What may cap the speed (Plan::cap_by), past the legs' own indices. */
constexpr int kCapLevelIn = 100;
constexpr int kCapWalk = 101;
constexpr int kCapTilt = 102;
constexpr int kCapSeat = 103;
constexpr int kCapFore = 104;
constexpr int kCapAfterLevelIn = 200;
/**
 * Rounds of the planned seat and the drive under its forward shifts
 * (plan_seat), each timing the crossing at the last round's drive.
 */
constexpr int kSeatDriveRounds = 4;
/**
 * The drive's speed under the seat's shift, cm/s: rounds that change it
 * by no more than this anywhere have settled.
 */
constexpr double kSeatDriveSettledCmS = 0.5;
/** Rounds of the speed envelope (each may add caps). */
constexpr int kMaxSpeedRounds = 24;
/**
 * A tilted plan's easings are made at this share of tilt_rate_deg_per_sec where its speeds give
 * them the time (and the plan still verifies), else at the whole rate.
 */
constexpr double kGentleTiltShare = 2.0 / 3.0;
/**
 * A tilted plan whose samples fail at its own speeds (but stand still) is made again slower over
 * them -- this share of its speed there, this far (cm) either side, never under the floor -- at
 * most this many times before its tilt is made larger (tilt_plan).
 */
constexpr double kSlowTiltShare = 0.7;
constexpr double kSlowTiltPadCm = 20.0;
constexpr int kMaxSlowTiltRounds = 3;
constexpr int kMaxSlowTiltAttempts = 12;
/**
 * The slowed tilt search looks only for a tilt at least this much (deg of inclination) less than
 * the one found at the plans' speeds: a degree is worth the floor speed the slowing costs; a
 * fraction of one is not.
 */
constexpr double kSlowTiltGainDeg = 1.0;
constexpr int kSlowTiltLargerTries = 4;
/**
 * Slowed where the search at the plans' speeds found no tilt within the limit: the candidates'
 * least tilts, and this many larger tries; its work at most this share of the planner's before it
 * (over_slow_work).
 */
constexpr int kSlowTiltWhenNoneLargerTries = 0;
constexpr double kSlowTiltWhenNoneWorkShare = 0.5;
/** Up to this many planned stops. */
constexpr int kMaxStops = 4;
/**
 * Each fallback (tilt; tilt and stops; stops) is planned on at most this
 * many of the level search's candidates (those it suits best first).
 */
constexpr int kMaxFallbackCandidates = 3;
/**
 * Where no candidate's least tilt verifies at the plan's speeds, the stretches a candidate's plan
 * failed about are tried this much (deg, as its pick measures them) larger (up to
 * max_planned_tilt_deg; search_tilts).
 */
constexpr double kTiltEscalationDeg[] = {0.25, 0.5, 1.0};
/** Failing samples closer than this (cm) are one stretch for the fallbacks. */
constexpr double kMergeFailCm = 12.0;
/** Kept in hand between one wheel taking load and the next lifting (s). */
constexpr double kGapMarginSeconds = 0.1;
/**
 * A pose this far short of the margin at the corridor's middle is not looked for elsewhere in it
 * (cm): the corners' fore/aft and the centre of mass move it much less.
 */
constexpr double kHopelessMarginCm = 8.0;
/** Lift and landing times are kept per speed to this (cm/s). */
constexpr double kTimingSpeedStep = 0.5;
/** No value: a path's free start, or a sample with no wish (hold). */
constexpr double kNoValue = 1e300;
/** No cap (cm/s). */
constexpr double kNoCap = 1e9;
/** Rounds of slowing for the seat's shift (plan_seat). */
constexpr int kSeatPathRounds = 6;

enum class Fail : std::uint8_t {
  NONE,
  /** No pose even standing still, with these centre-wheel paths. */
  STATIC,
  /** Only below the floor speed. */
  SLOW,
  /** The chassis height cannot follow its corridor. */
  HEIGHT,
  /** The verification found something. */
  VERIFY,
};

/**
 * Bands and asymmetric rates: the path through every band, rising no more than up[k] and falling no
 * more than down[k] from sample k - 1 to k, as near wish (kNoValue: hold) as it may. Start, unless
 * kNoValue, is where it must begin.
 */
bool rate_path(std::span<const Vec2d> bands, std::span<const double> up,
               std::span<const double> down, double start, std::span<const double> wish,
               std::vector<double> &out, int &out_stuck) {
  const int n = count(bands);
  out_stuck = kNone;
  out.resize(n);
  if (n == 0) {
    return false;
  }
  std::vector<Vec2d> tube(bands.begin(), bands.begin() + n);
  if (start < kNoValue) {
    tube[0][0] = max(tube[0].x(), start);
    tube[0][1] = min(tube[0].y(), start);
  }
  for (int k = 0; k < n; ++k) {
    if (k > 0) {
      tube[k][0] = max(tube[k].x(), tube[k - 1].x() - down[k]);
      tube[k][1] = min(tube[k].y(), tube[k - 1].y() + up[k]);
    }
    if (tube[k].x() > tube[k].y() + 1e-9) {
      out_stuck = k;
      return false;
    }
  }
  for (int k = n - 2; k >= 0; --k) {
    tube[k][0] = max(tube[k].x(), tube[k + 1].x() - up[k + 1]);
    tube[k][1] = min(tube[k].y(), tube[k + 1].y() + down[k + 1]);
    if (tube[k].x() > tube[k].y() + 1e-9) {
      out_stuck = k;
      return false;
    }
  }
  for (int k = 0; k < n; ++k) {
    double lo = tube[k].x(), hi = max(tube[k].x(), tube[k].y());
    if (k > 0) {
      lo = max(lo, out[k - 1] - down[k]);
      hi = min(hi, out[k - 1] + up[k]);
    }
    const double want =
        has(wish, k) && wish[k] < kNoValue ? wish[k] : (k > 0 ? out[k - 1] : 0.5 * (lo + hi));
    out[k] = clamp(want, lo, max(lo, hi));
  }
  return true;
}

/**
 * A trapezoid tracker: a command at c moving at cv toward target, at
 * most speed, changing its speed by at most accel. One step of dt.
 */
void track_step(double &c, double &cv, double target, double speed, double accel, double dt) {
  const double gap = target - c;
  const double want = sign(gap) * min(speed, sqrt(2.0 * accel * abs(gap)));
  cv += clamp(want - cv, -accel * dt, accel * dt);
  c += cv * dt;
  if ((target - c) * gap < 0.0 && abs(cv) <= accel * dt * 1.01) {
    c = target;
    cv = 0.0;
  }
}

/**
 * A lifted wheel's clearance profile along the travel: the world height
 * its centre needs at each sample from K0 on.
 */
struct Profile {
  int k0 = 0;
  std::vector<double> z;

  double at(double s, double ds) const {
    if (count(z) == 0) {
      return 0.0;
    }
    const double f = s / ds - k0;
    const int i = clamp(floor_to_int(f), 0, count(z) - 1);
    const int j = min(i + 1, count(z) - 1);
    return lerp(z[i], z[j], clamp(f - i, 0.0, 1.0));
  }

  double max_over(double sa, double sb, double ds) const {
    double best = max(at(sa, ds), at(sb, ds));
    for (int k = ceil_to_int(sa / ds) - k0; k <= floor_to_int(sb / ds) - k0; ++k) {
      if (has(z, k)) {
        best = max(best, z[k]);
      }
    }
    return best;
  }
};

/**
 * What a leg's crossing is, given the centre wheels' paths and the chassis heights: where its
 * window begins and ends, its clearance profile, its planted and landed heights there, and its lift
 * and landing times by speed (filled as asked).
 */
struct LegGeom {
  int k_up = 0;
  int k_down = 0;
  Profile prof;
  double z_plant = 0.0;
  double z_land = 0.0;
  double z_top = 0.0;
  /** The profile is highest here before the landing (a descent's drop begins over the lip). */
  double s_drop_from = 0.0;
  /**
   * The leg's vertical speed (cm/s) for its lift and its landing: leg_speed, or less where its
   * crank's rate limit (PlannerLeg::max_crank_rate_rad_s) would not turn it through the move in the
   * time leg_speed would take.
   */
  double speed_up = 0.0;
  double speed_down = 0.0;
  /**
   * Everything above, and the leg, hashed (compute_geometry): the key of its lift and landing times
   * at a speed (Planner::lift_memo_ and plant_memo_), which depend on nothing else.
   */
  std::uint64_t key = 0;
};

/**
 * One crossing planned on two grids side by side (plan_crossing): each grid's plan once made -- its
 * stage and its work, then done -- for the other to read at its checks (Planner::stopped).
 */
struct GridRace {
  std::atomic<bool> done[2];
  PlanStage stage[2] = {PlanStage::REFUSED, PlanStage::REFUSED};
  std::int64_t work[2] = {0, 0};
  /** On the move: the work budget applies (over_grid_budget). */
  bool budget = false;

  GridRace() {
    done[0].store(false);
    done[1].store(false);
  }

  void publish(int slot, const CurbSchedule &plan) {
    stage[slot] = plan.is_valid() ? plan.stage : PlanStage::REFUSED;
    work[slot] = plan.plan_work;
    done[slot].store(true, std::memory_order_release);
  }
};
} // namespace

/** Samples from one to another, both among them. */
struct IndexRange {
  int first = 0;
  int last = 0;
};

class Planner {
public:
  explicit Planner(const PlannerInput &in_input, GridRace *in_race = nullptr, int in_slot = 0,
                   const std::atomic<bool> *in_give_up = nullptr)
      : in_(in_input)
      , m_(in_input)
      , t_(in_input.tuning)
      , race_(in_race)
      , slot_(in_slot)
      , give_up_(in_give_up) {}

  CurbSchedule run();

private:
  /** One candidate plan, sample by sample. */
  struct Plan {
    std::string name;
    std::vector<double> x[2];
    std::vector<double> pitch;
    std::vector<double> roll;
    std::vector<double> v_cap;
    /**
     * Caps the planned tilt's easings ask for (cm/s): they keep from one
     * speed envelope to the next.
     */
    std::vector<double> tilt_cap;
    /**
     * What set each sample's cap: kNone nothing, kCapLevelIn, kCapWalk, kCapTilt, kCapSeat,
     * kCapFore, kCapAfterLevelIn + leg, or the leg whose lead or tail it parts from the others.
     */
    std::vector<int> cap_by;
    std::vector<double> v;
    /**
     * The drive's speed under the planned seat's forward shifts (cm/s, kNoCap elsewhere;
     * plan_seat), kept from one speed envelope to the next as seat_cap is: the executor slows the
     * base by the seat's speed (ModelSeat::fore_slow_down_cm_s), and every lift and landing about a
     * shift is timed at that.
     */
    std::vector<double> fore_cap;
    /**
     * Where fore_cap slows the drive anywhere: the speed without it (the rider's, near enough,
     * where the seat shifts forward), from which the floor is taken; else empty.
     */
    std::vector<double> v_no_fore;
    std::vector<std::uint8_t> stop;
    std::vector<double> b;
    std::vector<double> b_lo;
    std::vector<double> b_hi;
    std::vector<double> margin;
    /** The seat's pivot fore/aft the pose was verified with (cm). */
    std::vector<double> seat_x;
    /**
     * Where the seat can be at each sample, following seat_x no faster than it shifts (fix_seat);
     * empty, the seat is free at every instant (PlanModel::seat_at chooses). Queries take it.
     */
    std::vector<double> seat_fix;
    /**
     * Where the seat may be at each sample (InstantResult::seat_band),
     * as Verify last found with the seat free.
     */
    std::vector<Vec2d> seat_band;
    /**
     * Caps the seat's shift asks for (cm/s), kept from one speed
     * envelope to the next as tilt_cap is (plan_seat).
     */
    std::vector<double> seat_cap;
    /**
     * seat_fix is the plan's seat (plan_seat), kept by ease_lifts; and the
     * last instant's own choice, where it goes once the crossing is over.
     */
    bool seat_planned = false;
    double seat_end_x = 0.0;
    /**
     * The level search planned its seat to weigh it (SeatChoice), whether
     * or not the seat planned: not planned again.
     */
    bool seat_weighed = false;
    /** A centre wheel's walk is the ground hold's (ground_hold_path). */
    bool ground_held = false;
    /** The centre wheels' paths are the search's (centre_paths_dp). */
    bool searched_paths = false;
    /**
     * Planned from a knot set (plan_knots): the set and how, for the
     * ground hold to plan it again.
     */
    bool from_knots = false;
    double knot[4] = {0.0, 0.0, 0.0, 0.0};
    bool knot_per_side = false;
    bool knot_drop_walk = false;
    /**
     * The knots are each centre wheel's own offsets from where it began
     * (Knot::from_start), not fore/afts.
     */
    bool knot_from_start = false;
    std::string knot_label;
    /** Off the ground and on the far side, as planned at the planned speed; and standing still. */
    std::vector<std::uint32_t> air;
    std::vector<std::uint32_t> far_side;
    /** Off the ground and touching down (InstantQuery::touching). */
    std::vector<std::uint32_t> touch;
    /**
     * Of Touch, the centre wheels down, not yet loaded, that count as carrying for their side's
     * rear corner's lift (Curb.RearLiftAtCentreTouchdown; carry_touching_centres).
     */
    std::vector<std::uint32_t> carry;
    std::vector<std::uint32_t> static_air;
    std::vector<std::uint32_t> static_far;
    std::vector<std::uint8_t> static_ok;
    std::vector<Fail> fail;
    std::vector<WheelPlan> wheels;
    std::vector<LegGeom> geom;
    bool built = false;
    bool height_ok = false;
    bool verified = false;
    double v_floor = 0.0;
    int stops = 0;
    int first_fail = kNone;
    std::string fail_why;
    /** Why a sample failed verification or the chassis height path, by sample. */
    std::unordered_map<int, std::string> why_at;

    int count_fails() const {
      int c = 0;
      for (Fail f : fail) {
        c += f != Fail::NONE;
      }
      return c;
    }
    /** Samples that do not stand even standing still: no speed or stop mends those. */
    int count_static() const {
      int c = 0;
      for (Fail f : fail) {
        c += f == Fail::STATIC;
      }
      return c;
    }
    /** Fewer standing failures, then fewer failures. */
    bool fails_less_than(const Plan &o) const {
      const int mine = count_static(), theirs = o.count_static();
      return mine != theirs ? mine < theirs : count_fails() < o.count_fails();
    }
  };

  bool setup(std::string &out_why);
  int index(double s) const { return clamp(round_to_int(s / ds_), 0, num_s_ - 1); }
  double s_at(int k) const { return k * ds_; }
  double centre_x0(int side) const {
    return centre_[side] != kNone ? in_.legs[centre_[side]].measured.x() : 0.0;
  }
  std::string leg_name(int leg) const {
    return has(in_.legs, leg) ? in_.legs[leg].name : std::string("?");
  }

  void init_plan(Plan &p, const std::string &name) const;
  void apply_level_in_cap(Plan &p) const;
  void passes(Plan &p) const;
  double leg_x_at(int leg, const Plan &p, int k, bool landed) const;
  double profile_z(int leg, double s, const Plan &p) const;
  void compute_geometry(Plan &p) const;
  void compute_static(Plan &p) const;
  /**
   * compute_static's sets alone (which wheels are up standing still at each
   * sample, which down on the far side), not whether the robot stands so.
   */
  void compute_static_masks(Plan &p) const;
  /** The legs a drive stance holds up from the start, as p is timed. */
  std::uint32_t held_from_start_mask(const Plan &p) const;
  void compute_timing(Plan &p) const;
  double lift_lead(const LegGeom &g, double v) const;
  double plant_time(int leg, const LegGeom &g, double v) const;
  double march_back(const Plan &p, double s, double seconds) const;
  /**
   * Where the executor begins the level-in (cm of travel): at once where the planner has it begin
   * as the crossing does, else the level-in's time before its end at the planned speed.
   */
  double level_in_start_s(const Plan &p) const;
  /** lift_lead with the leg rising at speed (cm/s); not cached. */
  double lift_lead_at(const LegGeom &g, double v, double speed) const;
  /**
   * The slowest rise (cm/s, kMinEasedLiftSpeed at least) that still
   * clears the window with the lift begun lead s before it at speed v.
   */
  double slowest_lift_speed(const LegGeom &g, double v, double lead) const;
  /**
   * Which wheels are off the ground, on the far side and touching down at
   * each sample, from the wheels' events (s_lift_start .. SLoaded).
   */
  void compute_air_masks(Plan &p) const;
  /** Seconds from sample ka to sample kb at p's speeds, dwells included. */
  double seconds_between(const Plan &p, int ka, int kb) const;
  /**
   * Every lift begun as early as the robot stands with the wheel up (up to lift_ease_seconds
   * earlier), its leg rising slower; a corner carried up in the drive stance whose eased lift
   * reaches the level-in stays up. True when any lift was eased (the air masks rebuilt).
   */
  bool ease_lifts(Plan &p) const;
  bool fix_seat(Plan &p) const;
  /**
   * The seat as it follows the instants' choices (fix_seat), the plan slowed where a pose needs it
   * further on (seat_cap) and verified with it -- with the drive under its forward shifts
   * (fore_cap, seat_drive_on) where that verifies, else without. False (p to be dropped) where
   * neither does.
   */
  bool plan_seat(Plan &p) const;
  /** plan_seat, with the drive under the seat's forward shifts (drive) or without. */
  bool plan_seat_pass(Plan &p, bool drive) const;
  /**
   * The seat from x0 at sample k0 as the executor moves it: toward each sample's choice within lo
   * .. Hi at up to shift_speed_cm_s, eased by shift_accel_cm_s2, the drive slowed under its forward
   * shifts as the executor slows it (into out_fore, kNoCap elsewhere).
   */
  void drive_seat_path(const Plan &p, int k0, double x0, std::span<const double> lo,
                       std::span<const double> hi, std::vector<double> &out_path,
                       std::vector<double> &out_fore) const;
  double march_fwd(const Plan &p, double s, double seconds) const;
  /**
   * The instant at sample k of p with these sets; no_carry: legs not to count as carrying though
   * p.carry has them (asking how the robot stands without them).
   */
  InstantQuery query(const Plan &p, int k, std::uint32_t air, std::uint32_t far_side,
                     std::uint32_t no_carry = 0) const;
  bool feasible(const InstantQuery &q, double b_guess, InstantResult *out = nullptr) const;
  /** Feasible, remembered in the plan by everything it is asked with. */
  bool stands(const Plan &p, const InstantQuery &q, double b_guess) const;
  std::uint64_t instant_key(const InstantQuery &q, double b_guess) const;
  double b_guess_at(const Plan &p, int k) const { return has(p.b, k) ? p.b[k] : b0_; }
  void speed_envelope(Plan &p) const;
  /**
   * per_side: each centre wheel's forward and aft stretches are its own side's front and rear
   * corner's time off the ground (a curb met at an angle: one side's corners go first), not where
   * both corners' overlap. drop_walk (down a curb): the forward stretch ends as the front corner
   * begins to set down (its SLand) rather than once it has taken load, so that the walk to XLift
   * begins there.
   */
  bool centre_paths_knots(Plan &p, double xf, double x_lift, double x_land, double xr, bool smooth,
                          bool per_side = false, bool drop_walk = false,
                          bool from_start = false) const;
  /**
   * With the hand-off and Curb.CentreGroundHoldCm: the centre wheel on side, its path just
   * planned in p (from at_floor's timing, within bands, up and down, toward wish, smoothed over
   * smooth, held still hold either side of its landing), walked again standing still over the
   * ground from where Curb.CentreGroundHoldFrom has its stand begin (ground_hold_start_k: by
   * default as it is set down, just past its window) until the last rear corner has landed -- as
   * deep as the seat at home needs, and no shallower again until its own side's rear has landed --
   * as far aft as it reaches; kept where its landing stays where it was.
   */
  void ground_hold_path(Plan &p, const Plan &at_floor, int side, std::span<const Vec2d> bands,
                        std::span<const double> up, std::span<const double> down,
                        std::span<const double> wish, double smooth, double hold) const;
  void centre_paths_dp(Plan &p) const;
  /**
   * Both centre wheels' paths searched together, on a grid of their
   * pairs, over samples ka to kb, from and back to the paths there.
   */
  void centre_paths_joint(Plan &p, int ka, int kb) const;
  /** The search's stages from ka to kb: every kDpStageCm, and either side of each planned stop. */
  std::vector<int> dp_stages(const Plan &q, int ka, int kb) const;
  /**
   * What an instant keeps, for the search: the least of its margin over the requirement and its
   * corridor over the least (very negative where it has no pose).
   */
  double dp_score(const InstantQuery &q, double b_guess) const;
  /** The time (s) from sample k - 1 to k at the planned speed (a planned stop's dwell apart). */
  double step_seconds(const Plan &p, int k) const {
    return ds_ / max(kMinTimingSpeed, 0.5 * (p.v[k] + p.v[k - 1]));
  }
  /**
   * The slowest the robot can be at sample k braking from the speed it
   * enters at (cm/s): the entry speed braked at Deceleration.
   */
  double entry_curve(int k) const {
    const double e = max(0.0, in_.entry_speed_cm_s);
    const double dec = max(1.0, static_cast<double>(t_.deceleration));
    return sqrt(max(0.0, e * e - 2.0 * dec * s_at(k)));
  }
  /**
   * The speed (cm/s) a sample is capped at when nothing caps it: the
   * cruise speed -- or, entering faster, braking down to it.
   */
  double free_cap(int k) const { return max(cruise_, entry_curve(k)); }
  /**
   * The step from sample k - 1 to k is a planned stop's dwell: the robot at
   * rest at k - 1 while the centre wheels and the chassis re-pose.
   */
  static bool is_dwell(const Plan &p, int k) {
    return k > 0 && has(p.stop, k - 1) && p.stop[k - 1] != 0;
  }
  /**
   * How long the dwell at stop sample k lasts (s): the centre wheels' and the chassis' moves to
   * sample k + 1's, within center_shift_speed and base_height_speed, and a settle.
   */
  double dwell_seconds(const Plan &p, int k) const;
  /**
   * The reach of a centre wheel's 5-bar fore/aft (cm): the columns of its
   * grid with a span of heights inside leg_range_margin.
   */
  Vec2d centre_reach_x(int side) const;
  /**
   * The most aft fore/aft (cm, chassis frame) from From down to To at which the centre wheel on
   * side, standing on the far level at sample k of At (its timing and the other centre wheel's
   * path), leaves the chassis a corridor: as wide as the rest of the robot leaves, up to
   * min_corridor_cm and Curb.CentreGroundHoldSlackCm. kNoValue where no fore/aft in the range does.
   */
  double deepest_standing_x(const Plan &at, int side, int k, double from, double to) const;
  /**
   * How far (cm) the plan walks its centre wheels fore/aft while they
   * are on the ground, from the level-in's end: both sides together.
   */
  double planted_walk_cm(const Plan &p) const;
  /**
   * The margin a pose with these wheels off the ground must keep: Req, and up a curb with
   * Curb.ClimbCentreHandOff kHandOffTripodReserveCm more where three wheels or fewer carry the
   * robot -- the seat there goes no further than a pose needs, and a stance with no wheel to spare
   * stood that much under its plan on a graded oblique climb.
   */
  double req_for(std::uint32_t airborne) const;
  /**
   * req_for an instant: its carried centre wheels (InstantQuery::carried) count as down for it
   * (Curb.CarriedCentreCountsDown; 0: as off the ground).
   */
  double req_for(const InstantQuery &q) const {
    return req_for(setting_carried_centre_counts_down.get() != 0 ? q.airborne
                                                                 : (q.airborne | q.carried));
  }
  /**
   * The centre hand-off for this crossing (centre_hand_off_on), and with it
   * Curb.RearLiftAtCentreTouchdown.
   */
  bool hand_off() const { return centre_hand_off_on(m_.is_climb(), in_.model); }
  bool touch_lift() const { return rear_lift_at_centre_touchdown_on(m_.is_climb(), in_.model); }
  double aft_walk_per_cm() const { return max_aft_walk_per_cm_now(m_.is_climb(), in_.model); }
  /**
   * How fast the seat shifts (cm/s) forward, and aft: no faster than the executor shifts it aft
   * with the drive making up the rider's speed (ModelSeat::aft_speed_up_cm_s;
   * Curb.SeatAftAtSpeedUp).
   */
  double seat_shift_speed(bool aft) const {
    const ModelSeat &seat = in_.model.seat;
    return aft && seat.aft_speed_up_cm_s > 0.0 && setting_seat_aft_at_speed_up.get() != 0
               ? min(seat.shift_speed_cm_s, seat.aft_speed_up_cm_s)
               : seat.shift_speed_cm_s;
  }
  /**
   * The sample a held centre wheel on side begins to stand still on the far level
   * (Curb.CentreGroundHoldFrom), on timed's timing and path: as it is set down, past its window by
   * Curb.CentreGroundHoldLandPadCm (2); once down (1); once loaded (0); smoothed over smooth and
   * held hold either side of its landing.
   */
  int ground_hold_start_k(const Plan &timed, int side, double smooth, double hold) const;
  /**
   * How far (cm of travel) the plan stands under below (cm) inside its
   * wheels with some wheel off the ground.
   */
  double low_margin_cm(const Plan &p, double below) const;
  void centre_status(const Plan &p, int leg, int k, double x, double v, bool &air,
                     bool &far_side) const;
  /**
   * By sample: inside the slowing into, or the rise out of, a planned stop (a run under the floor
   * that holds a stop); only there may the plan run under the floor.
   */
  std::vector<std::uint8_t> stop_runs(const Plan &p) const {
    std::vector<std::uint8_t> out;
    out.assign(num_s_, 0);
    for (int k = 0; k < num_s_; ++k) {
      if (!p.stop[k]) {
        continue;
      }
      for (int j = k; j >= 0 && (j == k || p.v[j] < floor_ - 1e-6); --j) {
        out[j] = 1;
      }
      for (int j = k; j < num_s_ && (j == k || p.v[j] < floor_ - 1e-6); ++j) {
        out[j] = 1;
      }
    }
    return out;
  }
  /** The first sample after the plan's rise from rest (0 when it starts at or above the floor). */
  int rise_end(const Plan &p) const;
  /**
   * Whether leg leg, a 5-bar at fore/aft x, is inside its keep-off window
   * at sample k: off the ground whatever the speed.
   */
  bool in_window(int leg, const Plan &, int k, double x) const {
    const double d = m_.distance_past(leg, s_at(k), x);
    return d >= d_up_[leg] && d < d_down_[leg];
  }
  bool height_path(Plan &p) const;
  bool verify_plan(Plan &p) const;
  void settle(Plan &p) const;
  /**
   * Speed, centre-wheel paths (search_x: searched; joint: and both wheels' pairs searched where
   * that leaves it failing), chassis height and verification.
   */
  void evaluate(Plan &p, bool search_x, bool joint = false) const;
  bool is_ok(const Plan &p) const { return p.height_ok && p.verified && p.first_fail == kNone; }
  /**
   * The sample to name a plan's failure by: the first that does not stand, is too slow or has no
   * chassis height, else the first that fails verification -- a height path that failed leaves
   * later checks failing only because of it.
   */
  static int first_fail_of(const Plan &p) {
    int first = kNone;
    for (int k = 0; k < count(p.fail); ++k) {
      if (p.fail[k] == Fail::STATIC || p.fail[k] == Fail::SLOW || p.fail[k] == Fail::HEIGHT) {
        return k;
      }
      if (first == kNone && p.fail[k] != Fail::NONE) {
        first = k;
      }
    }
    return first;
  }

  std::vector<IndexRange> fail_ranges(const Plan &p) const;
  bool try_tilt(std::span<const Plan *const> bases, Plan &out, std::string &out_why) const;
  /** A tilt search's candidate plan (try_tilt): its stretches and their least tilts. */
  struct BaseTilt {
    const Plan *base = nullptr;
    std::vector<IndexRange> ranges;
    /**
     * Each stretch's least tilt by the ring and by the square, and
     * whether each pick has one for every stretch within the limit.
     */
    std::vector<Vec2d> ring, square;
    bool has_ring = false, has_square = false;
    std::vector<std::uint8_t> has;
    /**
     * The most a stretch needs by the ring, within the limit or not
     * (least_tilt), and the least inclination either pick comes to.
     */
    double need = 0.0;
    double least = std::numeric_limits<double>::max();
    std::string why;
    /** The plan the least tilts were searched on. */
    Plan floor;
  };
  /**
   * The candidate plans' least tilts up to max_planned_tilt_deg, as the first tilt search found
   * them: a second search up to the same limit (slowed, where the first found none) takes them as
   * they are.
   */
  mutable std::vector<BaseTilt> tilt_bases_at_limit_;
  mutable bool tilt_bases_kept_ = false;
  /**
   * The samples of base that do not stand level at the floor speed, in stretches, and for each the
   * least tilt -- the least inclination of the base -- that keeps a pose there (has[r]: one within
   * max_planned_tilt_deg); adjacent stretches whose tilts could not be eased from one to the other
   * even at the floor speed are taken as one. out_need: the most any stretch needs (or would need).
   * True when every stretch has one. out_floor: the plan the search was made on (base at the floor
   * speed, with base's own sets where base at its speeds found no pose standing).
   */
  bool least_tilt(const Plan &base, std::vector<IndexRange> &ranges, std::vector<Vec2d> &tilts,
                  std::vector<std::uint8_t> &has, double &out_need, std::string &out_why,
                  Plan *out_floor = nullptr) const;
  /** Whether every kSearchEvery-th sample of range of p stands at tilt (pitch, roll; deg). */
  bool stands_over(const Plan &p, const IndexRange &range, const Vec2d &tilt) const;
  /**
   * The least inclination at which every sample of range of p stands, on rings kTiltGridDeg apart
   * (the ring pick: a ring's middle of its widest standing arc), up to max_tilt; beyond it,
   * out_beyond is the least ring (to twice the limit) with a tilt that would, and Out that tilt
   * (-1: none).
   */
  bool range_tilt(const Plan &p, const IndexRange &range, double max_tilt, Vec2d &out,
                  double &out_beyond) const;
  /**
   * P at the floor speed (the fewest wheels off the ground together a plan
   * may keep), its failing samples marked Static where they do not stand.
   */
  Plan at_floor(const Plan &base) const;
  /**
   * The plan tilted over ranges (and stopping at stops_at); with placements, where an easing
   * between stretches has too little time even at the floor, its other placements and the smaller
   * stretch left out are tried too. out_failing (when given and the plan fails): the stretches its
   * failing samples are nearest (both of two they lie between).
   */
  bool tilt_plan(const Plan &base, std::span<const IndexRange> ranges, std::span<const Vec2d> tilts,
                 std::span<const int> stops_at, Plan &out, std::string &out_why,
                 bool placements = true, std::vector<int> *out_failing = nullptr) const;
  bool try_stops(const Plan &base, Plan &out, std::string &out_why) const;
  bool try_stops_over(std::span<const Plan *const> bases, Plan &out, std::string &out_why) const;
  /**
   * The least tilt where it is enough and a planned stop where it is not (where every stretch has a
   * tilt within the limit, a stop at the one that needs the most).
   */
  bool try_mixed(std::span<const Plan *const> bases, Plan &out, std::string &out_why) const;
  /**
   * The planned tilt over p's samples at p's speeds (tilt_profile); the
   * easings that do not fit, in out_tight.
   */
  bool apply_tilt(Plan &p, std::span<const IndexRange> ranges, std::span<const Vec2d> tilts,
                  std::vector<TiltGap> *out_tight = nullptr,
                  std::span<const std::uint8_t> modes = {}, double rate_share = 1.0) const;
  /**
   * The drive stance as measured, and how it levels in: its margin, and whether the robot must
   * level in standing still. False, with why, when it cannot drive off in it at all.
   */
  bool approach_stance(std::string &out_why);
  /** Where a level-in that begins at once, driving off or rolling on, is done (S, cm). */
  double early_level_from() const;
  /**
   * Standing still, a level-in on the way that would leave the robot under
   * Curb.LevelInAtRestShare of the floor speed is made standing still instead
   * (level_in_at_rest), where the stance stands still.
   */
  void level_in_at_rest_if_slow();
  /**
   * The level-in's least margin, by a straight move from the drive stance
   * to the plan's first level pose (level_in_margin_cm; reported).
   */
  void measure_level_in(const Plan &p) const;
  std::string describe_fail(const Plan &p, int k) const;
  void output(const Plan &p, PlanClass plan_class, CurbSchedule &out) const;
  /** What sets p's floor, as a plan line (empty where it runs at the cruise). */
  std::string floor_why(const Plan &p) const;
  /** Output, with p's lifts eased (ease_lifts) where the eased plan still verifies. */
  void output_eased(const Plan &p, PlanClass plan_class, CurbSchedule &out) const;

  const PlannerInput &in_;
  PlanModel m_;
  const Tuning &t_;
  int n_ = 0;
  int num_s_ = 0;
  double ds_ = 1.0;
  double floor_ = 8.75;
  double cruise_ = 35.0;
  double req_ = 3.0;
  double level_from_s_ = 0.0;
  double level_in_seconds_ = 0.7;
  /** Where the level-in must end at the latest (S, cm): 30 cm short of the first window. */
  double level_in_latest_ = 0.0;
  /**
   * Rolling in a stance with the measured floor at a steady speed only: the speed is held (no
   * braking, no speeding up) until the level-in ends.
   */
  bool hold_through_level_in_ = false;
  /**
   * A stance under min_stability_margin (over the measured floor): the
   * level-in begins as the crossing does.
   */
  bool level_in_at_once_ = false;
  /**
   * The least margin of the level-in, by a straight move from the drive
   * stance to the first level pose (cm; reported, not required).
   */
  mutable double level_in_margin_cm_ = 0.0;
  /**
   * The drive stance's dynamic and static margins (cm), and whether the
   * robot levels in standing still.
   */
  double stance_margin_ = 0.0;
  double stance_static_margin_ = 0.0;
  bool level_in_at_rest_ = false;
  double b0_ = 0.0;
  std::vector<double> d_up_, d_down_, eps_, lambda_;
  /** The 5-bar legs, -Y side first ([0]), +Y ([1]); kNone where none. */
  int centre_[2] = {kNone, kNone};
  /** The rear corners, by side (bit per leg). */
  std::uint32_t rear_mask_[2] = {0u, 0u};
  /** For the plan lines: how long each part took (s). */
  mutable double time_geometry_ = 0.0, time_speed_ = 0.0, time_dp_ = 0.0, time_height_ = 0.0,
                 time_verify_ = 0.0, time_tilt_ = 0.0;
  /**
   * By stage (s): the level search, the tilt search's least tilts and its tilted plans, the ground
   * holds, the output (its seat); and the tilted plans made.
   */
  mutable double time_level_stage_ = 0.0, time_least_tilts_ = 0.0, time_tilt_plans_ = 0.0,
                 time_holds_ = 0.0, time_output_ = 0.0;
  mutable int count_tilt_plans_ = 0;
  mutable int count_feasible_ = 0;
  /**
   * The plan's work: instants of the robot model evaluated (the same for
   * the same input; CurbSchedule::plan_work).
   */
  mutable std::int64_t work_ = 0;
  /**
   * Whether an instant stands, by everything it was asked with (instant_key); and the chassis
   * heights it allows with the margin (height_path), likewise: the planner's, not a plan's -- an
   * instant is the same instant whichever plan asks, and a plan copied does not carry them.
   */
  mutable std::unordered_map<std::uint64_t, bool> stand_memo_;
  mutable std::unordered_map<std::uint64_t, Vec2d> band_memo_;
  /**
   * A leg's lift lead and landing time by its geometry and the speed
   * (LegGeom::key, lift_lead, plant_time).
   */
  mutable std::unordered_map<std::uint64_t, double> lift_memo_;
  mutable std::unordered_map<std::uint64_t, double> plant_memo_;
  /**
   * The ground hold (ground_hold_path) left out: a knot set planned again
   * without it where it did not plan level.
   */
  mutable bool ground_hold_off_ = false;
  /**
   * How far aft (cm, the chassis frame) a held centre wheel may stand at most, per side: from a
   * held plan that did not plan level where its hold stood the wheel deep (the corridor falling
   * faster than the chassis may follow, as a 5-bar folds aft at the foot of a curb), so that the
   * plan made again holds it shallower there. kNoValue: none.
   */
  mutable double ground_hold_aft_most_x_[2] = {-kNoValue, -kNoValue};
  /**
   * Where a held centre wheel's stand begins for the plan being held (Curb.CentreGroundHoldFrom's
   * values); -1: that setting's. A held plan that does not plan level, or plans slower
   * than kept, is planned again holding from the load (0).
   */
  mutable int ground_hold_from_now_ = -1;
  int hold_from() const {
    return ground_hold_from_now_ >= 0 ? ground_hold_from_now_
                                      : setting_centre_ground_hold_from.get();
  }
  /** One line per candidate tried, for the plan lines. */
  mutable std::vector<std::string> tried_;
  /**
   * Said in the plan's summary line when the tilt planned is more than
   * the least (its least did not verify at the plan's speeds).
   */
  mutable std::string tilt_note_;
  /**
   * The two grids a crossing is planned on side by side (plan_crossing), and which this is; the
   * stage this grid is in (no plan it can still make ranks above it); and once it has stopped
   * early, why.
   */
  GridRace *race_ = nullptr;
  int slot_ = 0;
  /**
   * Set once the plan this planner makes is no longer wanted (plan_crossing's
   * whole-reach plan beside the rider's seat travel): it stops.
   */
  const std::atomic<bool> *give_up_ = nullptr;
  mutable PlanStage stage_ = PlanStage::LEVEL;
  mutable std::string stopped_why_;
  /**
   * Whether to stop: the other grid has finished with a plan that ranks above anything left to this
   * one (its stage later than this one's now -- and, on the move, sure to be kept against this
   * one's work), or, on the move, this one's work is over its budget against it. Either way the
   * plan this grid would make is not the one kept, so stopping changes nothing but the time. Or the
   * plan is no longer wanted (give_up), or this grid's work is over the planning budget
   * (Curb.PlanWorkBudget) with no fallback plan in hand. Sticky, but for a budget stop a found
   * plan takes back (keep_in_hand).
   */
  bool stopped() const;
  /** A grid stopped early: a refusal saying why. */
  CurbSchedule &stopped_plan(CurbSchedule &out) const;
  /**
   * The stop is the planning budget's (not give_up's, nor the grid race's):
   * the one stop a plan in hand is not given up for.
   */
  mutable bool budget_stop_ = false;
  /**
   * A fallback search has found its plan: the planning budget no longer stops this grid, so the
   * plan is not refused for the work that found it (or that a search for a better one spent), nor
   * put out without its ground hold and seat path because the budget ran out during them.
   */
  mutable bool plan_in_hand_ = false;
  /**
   * Called with a fallback plan found, before it is held and put out: whether to go on with it. A
   * budget stop is taken back and the budget no longer applies (plan_in_hand_); a grid no longer
   * wanted, or one whose plan the other grid's is kept against, stays stopped, since discarding its
   * plan changes nothing.
   */
  bool keep_in_hand() const {
    if (!stopped_why_.empty() && !budget_stop_) {
      return false;
    }
    stopped_why_.clear();
    budget_stop_ = false;
    plan_in_hand_ = true;
    return !stopped();
  }
  /**
   * The tilted plans' attempts made slower (tilt_plan) left for this crossing: each costs a plan,
   * so a crossing every tilt of which fails does not spend kMaxSlowTiltRounds on each.
   */
  mutable int slow_attempts_left_ = kMaxSlowTiltAttempts;
  /**
   * The slowed tilt search where none was found at the plans' speeds makes no plan once the
   * planner's work is past this (instants; under 0 no limit): kSlowTiltWhenNoneWorkShare of the
   * work before it.
   */
  mutable std::int64_t slow_work_limit_ = -1;
  bool over_slow_work() const { return slow_work_limit_ >= 0 && work_ > slow_work_limit_; }
  /**
   * The tilt search's second pass: its plans may be made slower over the samples that fail at their
   * speeds (tilt_plan), and it looks only for a tilt under tilt_ceiling_deg_ (deg of inclination;
   * under 0 none: up to max_planned_tilt_deg).
   */
  mutable bool slow_tilt_ = false;
  mutable double tilt_ceiling_deg_ = -1.0;

  /**
   * A fork (Fork): the planner whose memos it reads where its own have
   * nothing, and its work when forked.
   */
  const Planner *parent_ = nullptr;
  std::int64_t work_at_fork_ = 0;
  /**
   * A copy of this planner to make a candidate plan on beside others (Curb.PlanForks): everything
   * but the memos, which it reads here and keeps its own of, and the plan lines, its own. A fork
   * does not fork.
   */
  std::unique_ptr<Planner> fork() const;
  bool is_fork() const { return parent_ != nullptr; }
  /**
   * What a fork learned joins this planner: its memos always; with taken -- its plan taken where
   * one at a time would have made it -- its work, its plan lines, its part of the plan times and
   * its stop.
   */
  void join(Planner &f, bool taken) const;
  /**
   * How many forks to make at once here (1: none; never in a fork, nor
   * in the tilt search made slower, whose attempts are counted).
   */
  int forks_now() const { return is_fork() || slow_tilt_ ? 1 : plan_forks(); }
};

std::unique_ptr<Planner> Planner::fork() const {
  // (The memos, the plan lines and the tilt search's kept candidates moved
  // aside for the copy and back.)
  std::unordered_map<std::uint64_t, bool> stand = std::move(stand_memo_);
  std::unordered_map<std::uint64_t, Vec2d> band = std::move(band_memo_);
  std::unordered_map<std::uint64_t, double> lift = std::move(lift_memo_);
  std::unordered_map<std::uint64_t, double> plant = std::move(plant_memo_);
  std::vector<std::string> lines = std::move(tried_);
  std::vector<BaseTilt> at_limit = std::move(tilt_bases_at_limit_);
  std::unique_ptr<Planner> f(new Planner(*this));
  stand_memo_ = std::move(stand);
  band_memo_ = std::move(band);
  lift_memo_ = std::move(lift);
  plant_memo_ = std::move(plant);
  tried_ = std::move(lines);
  tilt_bases_at_limit_ = std::move(at_limit);
  f->parent_ = this;
  f->work_at_fork_ = work_;
  f->time_geometry_ = f->time_speed_ = f->time_dp_ = f->time_height_ = f->time_verify_ =
      f->time_tilt_ = 0.0;
  f->time_level_stage_ = f->time_least_tilts_ = f->time_tilt_plans_ = f->time_holds_ =
      f->time_output_ = 0.0;
  f->count_tilt_plans_ = 0;
  f->count_feasible_ = 0;
  return f;
}

void Planner::join(Planner &f, bool taken) const {
  // (The memos are exact: an instant answers the same whichever fork asked.)
  stand_memo_.merge(f.stand_memo_);
  band_memo_.merge(f.band_memo_);
  lift_memo_.merge(f.lift_memo_);
  plant_memo_.merge(f.plant_memo_);
  if (!taken) {
    return;
  }
  work_ += f.work_ - f.work_at_fork_;
  count_feasible_ += f.count_feasible_;
  count_tilt_plans_ += f.count_tilt_plans_;
  time_geometry_ += f.time_geometry_;
  time_speed_ += f.time_speed_;
  time_dp_ += f.time_dp_;
  time_height_ += f.time_height_;
  time_verify_ += f.time_verify_;
  append(tried_, std::move(f.tried_));
  if (stopped_why_.empty() && !f.stopped_why_.empty()) {
    stopped_why_ = f.stopped_why_;
    // (And whose stop it is: a fork's budget stop read as the race's
    // would refuse a plan found in that fork.)
    budget_stop_ = f.budget_stop_;
  }
}

// --- setup -----------------------------------------------------------------------------

bool Planner::setup(std::string &out_why) {
  n_ = m_.num_legs();
  if (n_ < 3 || n_ > kMaxPlanLegs) {
    out_why = text("the planner takes 3 to %d legs, not %d", kMaxPlanLegs, n_);
    return false;
  }
  if (!in_.terrain.valid) {
    out_why = "no terrain to plan on";
    return false;
  }
  // A heading near parallel to the edge (or away from it) never crosses it:
  // the travel to each wheel's window would run to metres.
  if (m_.normal_share() < kMinApproachCos) {
    out_why = text("the heading is %.0f deg off square to the edge: too oblique to cross",
                   rad_to_deg(acos(clamp(m_.normal_share(), -1.0, 1.0))));
    return false;
  }
  cruise_ = max(1.0, static_cast<double>(t_.drive_speed));
  floor_ = clamp(static_cast<double>(t_.min_speed_fraction), 0.0, 1.0) * cruise_;
  req_ = t_.min_stability_margin;
  b0_ = in_.origin_z;
  int num_centres = 0;
  for (int i = 0; i < n_; ++i) {
    if (m_.is_centre(i)) {
      ++num_centres;
      centre_[m_.side(i)] = i;
    } else if (m_.axle(i) == Axle::REAR) {
      rear_mask_[m_.side(i)] |= 1u << i;
    }
  }
  if (num_centres > 2 || (num_centres == 2 && (centre_[0] == kNone || centre_[1] == kNone))) {
    out_why = "the planner walks at most two 5-bar legs, one on either side";
    return false;
  }
  d_up_.resize(n_);
  d_down_.resize(n_);
  eps_.resize(n_);
  lambda_.resize(n_);
  double s_last = 0.0;
  double s_first = std::numeric_limits<double>::max();
  for (int i = 0; i < n_; ++i) {
    keep_off_window(m_.radius(i), m_.tyre_width(i), m_.roll_direction(i), in_.terrain.edge_normal,
                    m_.is_climb(), t_, d_up_[i], d_down_[i], eps_[i], lambda_[i]);
    const double x = in_.legs[i].measured.x();
    if (m_.distance_past(i, 0.0, x) >= d_up_[i] - 1e-6) {
      out_why = text("the '%s' wheel is already %.1f cm past the edge, inside its keep-off window "
                     "(from %.1f cm): a crossing begun part way is not planned yet",
                     leg_name(i), m_.distance_past(i, 0.0, x), d_up_[i]);
      return false;
    }
    s_last = max(s_last, m_.travel_at(i, d_down_[i], x));
    s_first = min(s_first, m_.travel_at(i, d_up_[i], x));
  }
  // Past the last window: the longest landing tail at the cruise speed,
  // the centre wheels' walk home, and room.
  const double tail = cruise_ * 1.5 + 40.0 + t_.finish_clearance;
  if (!(s_last + tail < kMostTravelCm)) {
    out_why = text("the crossing would be %.0f m long, more than the %.0f m one is planned for",
                   0.01 * (s_last + tail), 0.01 * kMostTravelCm);
    return false;
  }
  num_s_ = max(2, ceil_to_int((s_last + tail) / ds_) + 1);

  // The level-in: from the drive stance to every leg on the near surface
  // under its wheel, level, at the chassis height the robot stands at now --
  // the legs' move (from a tilted stance, the base turning no faster than
  // tilt_rate_deg_per_sec / tilt_accel_deg_per_sec2), its lag, and a spare 0.3 s. It is done before
  // any wheel comes within 30 cm of its window; on a near surface sloping
  // more than kEarlyLevelInSlopeDeg it begins at once (the drive stance is
  // least stable there), and the plan is level from where it ends.
  double move = 0.0;
  for (int i = 0; i < n_; ++i) {
    const double x = in_.legs[i].measured.x();
    const double z = m_.support_z(i, m_.wheel_xy(i, 0.0, x), false) - b0_;
    move = max(move, abs(z - in_.legs[i].measured.y()));
  }
  // Every leg moves together along one S-curve in time (the executor's ramp): its share of the move
  // bounded so that no leg goes faster than leg_speed / leg_acceleration and the base turns --
  // pitch and roll together, along the straight way to level -- no faster than
  // tilt_rate_deg_per_sec / tilt_accel_deg_per_sec2.
  const double turn = length(in_.attitude_deg);
  const double share_rate =
      min(max(0.1, static_cast<double>(t_.tilt_rate_deg_per_sec)) / max(turn, 1e-3),
          max(1.0, static_cast<double>(t_.leg_speed)) / max(move, 1e-3));
  const double share_accel =
      min(max(0.1, static_cast<double>(t_.tilt_accel_deg_per_sec2)) / max(turn, 1e-3),
          max(1.0, static_cast<double>(t_.leg_acceleration)) / max(move, 1e-3));
  level_in_seconds_ = s_curve_seconds(1.0, share_rate, share_accel) + t_.servo_lag_seconds + 0.3;
  level_in_latest_ = max(0.0, s_first - 30.0 / m_.normal_share());
  // On a near surface sloping more than kEarlyLevelInSlopeDeg the level-in begins as soon as the
  // crossing does (the drive stance is least stable there); elsewhere it ends 30 cm short of the
  // first window.
  level_from_s_ = in_.terrain.near_side.slope_deg() > kEarlyLevelInSlopeDeg ? early_level_from()
                                                                            : level_in_latest_;
  if (!approach_stance(out_why)) {
    return false;
  }
  level_in_at_rest_if_slow();
  return true;
}

void Planner::level_in_at_rest_if_slow() {
  // A robot standing still whose level-in on the way would be made under the floor speed -- the
  // plan holds its speed at the floor there (apply_level_in_cap: a late level-in is a slower start,
  // not a refusal), but its room is too short for the level-in's time at that speed, and the
  // executor's late level-in cap crawls under it -- levels in standing still instead, before it
  // moves, where its stance stands still: the same level-in, then the crossing from rest at the
  // plan's own speeds. A slower start, not a crawl once under way. (level_in_at_rest_share of the
  // floor, 1.3: a level-in can run over its planned time, which the executor's late level-in cap
  // then takes off the speed, and the measured speed lags the command.)
  const double share = level_in_at_rest_share();
  if (share <= 0.0 || level_in_at_rest_ || hold_through_level_in_ || level_from_s_ <= 0.0 ||
      level_in_seconds_ <= 0.0) {
    return;
  }
  const double e = max(0.0, in_.entry_speed_cm_s);
  if (e >= kStopSpeedCmS || stance_static_margin_ < req_ - 1e-9) {
    return;
  }
  // The time to level_from_s rising from E at Acceleration to C, then held at C.
  const double c = max(e + 1e-3, min(cruise_, share * floor_));
  const double acc = max(1.0, static_cast<double>(t_.acceleration));
  const double t_rise = (c - e) / acc;
  const double d_rise = e * t_rise + 0.5 * acc * t_rise * t_rise;
  const double time = level_from_s_ <= d_rise ? (sqrt(e * e + 2.0 * acc * level_from_s_) - e) / acc
                                              : t_rise + (level_from_s_ - d_rise) / c;
  if (time >= level_in_seconds_) {
    return;
  }
  level_in_at_rest_ = true;
  level_in_at_once_ = false;
  level_from_s_ = 0.0;
}

double Planner::early_level_from() const {
  // Levelling in from where it is, driving off: the distance the level-in takes from the entry
  // speed, rising at Acceleration to the cruise speed or braking at Deceleration down to it (never
  // past the 30 cm line).
  const double v0 = max(0.0, in_.entry_speed_cm_s);
  const double tl = level_in_seconds_;
  double dist = 0.0;
  if (v0 <= cruise_) {
    const double acc = max(1.0, static_cast<double>(t_.acceleration));
    const double t_rise = (cruise_ - v0) / acc;
    dist = tl <= t_rise ? v0 * tl + 0.5 * acc * tl * tl
                        : v0 * t_rise + 0.5 * acc * t_rise * t_rise + cruise_ * (tl - t_rise);
  } else {
    const double dec = max(1.0, static_cast<double>(t_.deceleration));
    const double t_fall = (v0 - cruise_) / dec;
    dist = tl <= t_fall ? v0 * tl - 0.5 * dec * tl * tl
                        : v0 * t_fall - 0.5 * dec * t_fall * t_fall + cruise_ * (tl - t_fall);
  }
  return min(dist, level_in_latest_);
}

bool Planner::approach_stance(std::string &out_why) {
  // The robot as it stands now, in the stance it drove up in: its legs where they are, the base at
  // its measured attitude, the wheels on the ground carrying it. It drives on in that stance until
  // the level-in is done. A planned pose keeps min_stability_margin braking and speeding up; this
  // one the planner did not choose, and is held to the measured floor,
  // min_live_stability_margin_cm:
  //  - with min_stability_margin to spare, it levels in on the way, as
  //    planned;
  //  - standing still in it with too little to drive off but enough to
  //    stand, it levels in first, standing still;
  //  - otherwise, with min_live_stability_margin_cm braking and speeding up,
  //    it levels in at once, driving off or rolling on;
  //  - rolling with less than that, but that much at a steady speed, it
  //    levels in at once holding its speed (no braking, no speeding up)
  //    until it is level -- if it is level before the first wheel comes
  //    within 30 cm of its window;
  //  - else it refuses.
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  std::uint32_t support = 0;
  for (int i = 0; i < n_; ++i) {
    xz.push_back(in_.legs[i].measured);
    support |= (in_.legs[i].off_ground ? 0u : 1u) << i;
  }
  stance_margin_ =
      m_.pose_margin_at(xz, support, 0, 0.0, b0_, in_.attitude_deg.x(), in_.attitude_deg.y(), true);
  stance_static_margin_ = m_.pose_margin_at(xz, support, 0, 0.0, b0_, in_.attitude_deg.x(),
                                            in_.attitude_deg.y(), false);
  level_in_at_rest_ = false;
  hold_through_level_in_ = false;
  level_in_at_once_ = false;
  if (stance_margin_ >= req_ - 1e-9) {
    return true;
  }
  const double e = max(0.0, in_.entry_speed_cm_s);
  const double live = max(0.0, static_cast<double>(t_.min_live_stability_margin_cm));
  if (e < kStopSpeedCmS && stance_static_margin_ >= req_ - 1e-9) {
    level_in_at_rest_ = true;
    level_from_s_ = 0.0;
    return true;
  }
  if (stance_margin_ >= live - 1e-9) {
    level_in_at_once_ = true;
    level_from_s_ = min(level_from_s_, early_level_from());
    return true;
  }
  if (e >= kStopSpeedCmS && stance_static_margin_ >= live - 1e-9) {
    hold_through_level_in_ = true;
    level_from_s_ = e * level_in_seconds_;
    if (level_from_s_ <= level_in_latest_ + 1e-9) {
      return true;
    }
    out_why = text("the drive stance the robot rolls in at %.1f cm/s (pitch %+.1f, roll %+.1f deg) "
                   "stands only %.2f cm inside its wheels braking or speeding up "
                   "(MinLiveStabilityMarginCm %.1f): holding that speed it would level in only "
                   "%.0f cm on, past the %.0f cm it has before the first wheel nears the edge",
                   e, in_.attitude_deg.x(), in_.attitude_deg.y(), stance_margin_, live,
                   level_from_s_, level_in_latest_);
    return false;
  }
  out_why =
      text("the drive stance the robot is %s in (pitch %+.1f, roll %+.1f deg) stands only %.2f cm "
           "inside its wheels braking or speeding up and %.2f standing still "
           "(MinLiveStabilityMarginCm %.1f, MinStabilityMargin %.1f)",
           e < kStopSpeedCmS ? "standing" : text("rolling at %.1f cm/s", e), in_.attitude_deg.x(),
           in_.attitude_deg.y(), stance_margin_, stance_static_margin_, live, req_);
  return false;
}

double Planner::dwell_seconds(const Plan &p, int k) const {
  if (!has(p.stop, k) || !p.stop[k] || k + 1 >= num_s_) {
    return 0.0;
  }
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  const double bh = max(0.1, static_cast<double>(t_.base_height_speed));
  double move = abs(p.b[k + 1] - p.b[k]) / bh;
  for (int side = 0; side < 2; ++side) {
    if (centre_[side] != kNone) {
      move = max(move, abs(p.x[side][k + 1] - p.x[side][k]) / css);
    }
  }
  // The walk, its servo lag and a settle; a stop is a stop even with
  // nothing to move.
  return move + t_.servo_lag_seconds + kLegSettleSeconds;
}

double Planner::req_for(std::uint32_t airborne) const {
  if (!hand_off() || !in_.model.seat.shifts()) {
    return req_;
  }
  int down = 0;
  for (int i = 0; i < n_; ++i) {
    down += ((airborne >> i) & 1u) ? 0 : 1;
  }
  return down <= 3 ? req_ + kHandOffTripodReserveCm : req_;
}

double Planner::low_margin_cm(const Plan &p, double below) const {
  // From the level-in on: no margin is worked out before it (Verify), and a corner held up from the
  // start would count the approach as travel near the floor.
  double cm = 0.0;
  for (int k = max(1, index(level_from_s_) + 1);
       k < num_s_ && k < count(p.margin) && k < count(p.air); ++k) {
    if (p.air[k] != 0 && p.margin[k] < below) {
      cm += s_at(k) - s_at(k - 1);
    }
  }
  return cm;
}

double Planner::planted_walk_cm(const Plan &p) const {
  double walk = 0.0;
  for (int side = 0; side < 2; ++side) {
    const int leg = centre_[side];
    if (leg == kNone || !has(p.wheels, leg) || count(p.x[side]) != num_s_) {
      continue;
    }
    const WheelPlan &w = p.wheels[leg];
    for (int k = max(1, index(level_from_s_) + 1); k < num_s_; ++k) {
      const double s = s_at(k);
      if (s < w.s_lift_start || s > w.s_loaded) {
        walk += abs(p.x[side][k] - p.x[side][k - 1]);
      }
    }
  }
  return walk;
}

Vec2d Planner::centre_reach_x(int side) const {
  const int leg = centre_[side];
  if (leg == kNone) {
    return Vec2d(0.0, -1.0);
  }
  // Where the 5-bar can stand its wheel: a column of its grid with heights
  // to spare inside leg_range_margin either end.
  const double m2 = 2.0 * t_.leg_range_margin + 1.0;
  double lo = std::numeric_limits<double>::max(), hi = -std::numeric_limits<double>::max();
  for (double x = -40.0; x <= 40.0 + 1e-9; x += 1.0) {
    const Vec2d r = m_.reach(leg, x);
    if (r.y() - r.x() >= m2) {
      lo = min(lo, x);
      hi = max(hi, x);
    }
  }
  const double x0 = centre_x0(side);
  return lo <= hi ? Vec2d(min(lo, x0), max(hi, x0)) : Vec2d(x0, x0);
}

double Planner::deepest_standing_x(const Plan &at, int side, int k, double from, double to) const {
  const int leg = centre_[side];
  if (leg == kNone || !has(at.air, k) || !has(at.far_side, k)) {
    return kNoValue;
  }
  // The wheel on its far surface, carrying; the rest as the plan has them at its speed, and
  // standing still there (the robot stopped with every wheel down that need not be up).
  const double slack = max(0.0, static_cast<double>(setting_centre_ground_hold_slack.get()));
  InstantQuery qs[2];
  Vec2d rest[2];
  double need[2];
  int num_q = 0;
  for (int still = 0; still < 2; ++still) {
    const std::vector<std::uint32_t> &air_of = still ? at.static_air : at.air;
    const std::vector<std::uint32_t> &far_of = still ? at.static_far : at.far_side;
    if (!has(air_of, k) || !has(far_of, k)) {
      continue;
    }
    InstantQuery &q = qs[num_q];
    q = query(at, k, air_of[k] & ~(1u << leg), far_of[k] | (1u << leg));
    q.x[leg] = from;
    ++work_;
    const InstantResult r = m_.evaluate(q, b_guess_at(at, k), false, leg);
    if (r.lo > r.hi) {
      return kNoValue;
    }
    rest[num_q] = Vec2d(r.lo, r.hi);
    need[num_q] = min(r.hi - r.lo, static_cast<double>(t_.min_corridor_cm) + slack);
    ++num_q;
  }
  // From the forward end aft, a centimetre at a time: the deepest of the fore/afts joined to the
  // first that does (its reach narrows the further it stands from where it hangs).
  double deepest = kNoValue;
  for (double x = from; x >= to - 1e-9; x -= 1.0) {
    bool ok = num_q > 0;
    for (int q = 0; q < num_q && ok; ++q) {
      const Vec2d band = m_.planted_band(leg, qs[q], x);
      ok = band.x() <= band.y() &&
           min(rest[q].y(), band.y()) - max(rest[q].x(), band.x()) >= need[q] - 1e-9;
    }
    if (ok) {
      deepest = x;
    } else if (deepest < kNoValue) {
      break;
    }
  }
  return deepest;
}

void Planner::init_plan(Plan &p, const std::string &name) const {
  p = Plan();
  p.name = name;
  for (int side = 0; side < 2; ++side) {
    p.x[side].assign(num_s_, centre_x0(side));
  }
  p.pitch.assign(num_s_, 0.0);
  p.roll.assign(num_s_, 0.0);
  p.v_cap.resize(num_s_);
  for (int k = 0; k < num_s_; ++k) {
    p.v_cap[k] = free_cap(k);
  }
  p.tilt_cap.assign(num_s_, kNoCap);
  p.cap_by.assign(num_s_, kNone);
  p.v.assign(num_s_, cruise_);
  p.stop.assign(num_s_, 0);
  p.b.assign(num_s_, b0_);
  p.b_lo.assign(num_s_, 0.0);
  p.b_hi.assign(num_s_, 0.0);
  p.margin.assign(num_s_, 0.0);
  p.seat_x.assign(num_s_, in_.model.seat.zero_pivot.x());
  p.seat_band.assign(num_s_, Vec2d(1.0, 0.0));
  p.seat_cap.assign(num_s_, kNoCap);
  p.fore_cap.assign(num_s_, kNoCap);
  p.air.assign(num_s_, 0);
  p.far_side.assign(num_s_, 0);
  p.touch.assign(num_s_, 0);
  p.carry.assign(num_s_, 0);
  p.static_air.assign(num_s_, 0);
  p.static_far.assign(num_s_, 0);
  p.static_ok.assign(num_s_, 1);
  p.fail.assign(num_s_, Fail::NONE);
  p.wheels.resize(n_);
  p.geom.resize(n_);
  apply_level_in_cap(p);
}

void Planner::apply_level_in_cap(Plan &p) const {
  // A start too close for the level-in at full speed: slow enough that it is done by level_from_s
  // -- the most speed C at which, rising from the entry speed at Acceleration (or braking from it
  // at Deceleration, no sooner) and held at C, the robot takes level_in_seconds to get there. Never
  // under the floor: a level-in that is late is a slower start, not a refusal.
  if (level_from_s_ <= 0.0 || level_in_seconds_ <= 0.0) {
    return;
  }
  const double e = max(0.0, in_.entry_speed_cm_s);
  if (hold_through_level_in_) {
    // At the speed it rolls in at, no more, no less, until it is level.
    for (int k = 0; k <= index(level_from_s_); ++k) {
      p.v_cap[k] = e;
      p.cap_by[k] = kCapLevelIn;
    }
    return;
  }
  const double acc = max(1.0, static_cast<double>(t_.acceleration));
  const double dec = max(1.0, static_cast<double>(t_.deceleration));
  const int kl = index(level_from_s_);
  auto speed_at = [&](double c, int k) {
    const double s = s_at(k);
    return e > c ? max(c, sqrt(max(0.0, e * e - 2.0 * dec * s)))
                 : min(c, sqrt(e * e + 2.0 * acc * s));
  };
  auto seconds = [&](double c) {
    double time = 0.0;
    for (int k = 1; k <= kl; ++k) {
      time += ds_ / max(kMinTimingSpeed, 0.5 * (speed_at(c, k - 1) + speed_at(c, k)));
    }
    return time;
  };
  const double most = max(cruise_, e);
  if (seconds(most) >= level_in_seconds_) {
    return;
  }
  double lo = min(floor_, most), hi = most;
  if (seconds(lo) >= level_in_seconds_) {
    for (int n = 0; n < 30; ++n) {
      const double mid = 0.5 * (lo + hi);
      (seconds(mid) >= level_in_seconds_ ? lo : hi) = mid;
    }
  }
  for (int k = 0; k <= kl; ++k) {
    const double cap = speed_at(lo, k) + (e > lo ? 1e-9 : 0.0);
    if (p.v_cap[k] > cap) {
      p.v_cap[k] = cap;
      p.cap_by[k] = kCapLevelIn;
    }
  }
}

void Planner::passes(Plan &p) const {
  const double acc = max(1.0, static_cast<double>(t_.acceleration));
  const double dec = max(1.0, static_cast<double>(t_.deceleration));
  // Within the crossing (as last timed), no faster than crossing_speed_ratio times the tightest cap
  // there: one steady pace rather than a surge between hand-offs.
  int steady_from = num_s_, steady_to = -1;
  double steady_cap = std::numeric_limits<double>::max();
  if (t_.crossing_speed_ratio > 0.0f && count(p.wheels) > 0) {
    double first = std::numeric_limits<double>::max(), last = -std::numeric_limits<double>::max();
    for (const WheelPlan &w : p.wheels) {
      first = min(first, w.held_from_start ? w.s_land : w.s_lift_start);
      last = max(last, w.s_loaded);
    }
    steady_from = max(index(max(first, level_from_s_)), 0);
    steady_to = min(index(last), num_s_ - 1);
    double least = std::numeric_limits<double>::max();
    for (int k = steady_from; k <= steady_to; ++k) {
      // (The drive slowed under the seat's shift is no hand-off to pace by.)
      const bool fore =
          has(p.fore_cap, k) && p.fore_cap[k] < kNoCap && p.v_cap[k] >= p.fore_cap[k] - 1e-9;
      if (!p.stop[k] && !fore) {
        least = min(least, min(p.v_cap[k], free_cap(k)));
      }
    }
    if (least < std::numeric_limits<double>::max()) {
      steady_cap = static_cast<double>(t_.crossing_speed_ratio) * least;
    }
  }
  bool stops = false;
  const int k_held_in = hold_through_level_in_ ? index(level_from_s_) : -1;
  for (int k = 0; k < num_s_; ++k) {
    stops |= p.stop[k] != 0;
    // (Held at its entry speed through the level-in, apply_level_in_cap: not
    // braked to the cruise there by the free cap, entering faster.)
    double v = p.stop[k] ? 0.0 : (k <= k_held_in ? p.v_cap[k] : min(p.v_cap[k], free_cap(k)));
    if (k >= steady_from && k <= steady_to) {
      v = min(v, steady_cap);
    }
    v = k == 0 ? min(v, max(0.0, in_.entry_speed_cm_s))
               : min(v, sqrt(p.v[k - 1] * p.v[k - 1] + 2.0 * acc * ds_));
    p.v[k] = v;
  }
  for (int k = num_s_ - 2; k >= 0; --k) {
    p.v[k] = min(p.v[k], sqrt(p.v[k + 1] * p.v[k + 1] + 2.0 * dec * ds_));
  }
  // Smoothed over speed_smoothing_cm: the least over each window, then that averaged over it. Every
  // sample's window holds each sample that its average draws on, so the result is nowhere above the
  // speed it smooths.
  const int half = round_to_int(0.5 * static_cast<double>(t_.speed_smoothing_cm) / ds_);
  if (half > 0 && !stops) {
    std::vector<double> least;
    least.resize(num_s_);
    for (int k = 0; k < num_s_; ++k) {
      double l = p.v[k];
      for (int j = max(0, k - half); j <= min(num_s_ - 1, k + half); ++j) {
        l = min(l, p.v[j]);
      }
      least[k] = l;
    }
    for (int k = 0; k < num_s_; ++k) {
      double sum = 0.0;
      const int a = max(0, k - half), b = min(num_s_ - 1, k + half);
      for (int j = a; j <= b; ++j) {
        sum += least[j];
      }
      p.v[k] = min(p.v[k], sum / (b - a + 1));
    }
  }
}

int Planner::rise_end(const Plan &p) const {
  // As the run stats count it: the robot under way from rest has risen
  // once its speed stops climbing (or it started at the floor or more).
  if (count(p.v) == 0 || p.v[0] >= floor_ - 1e-6) {
    return 0;
  }
  for (int k = 0; k + 1 < num_s_; ++k) {
    if (p.v[k + 1] <= p.v[k] + 1e-9) {
      return k;
    }
  }
  return num_s_ - 1;
}

double Planner::march_back(const Plan &p, double s, double seconds) const {
  double time = 0.0;
  int k = index(s);
  while (k > 0 && time < seconds) {
    const double dt = ds_ / max(kMinTimingSpeed, 0.5 * (p.v[k] + p.v[k - 1]));
    if (time + dt >= seconds) {
      return s_at(k) - ds_ * (seconds - time) / dt;
    }
    time += dt;
    --k;
  }
  return s_at(k);
}

double Planner::level_in_start_s(const Plan &p) const {
  const bool early = level_in_at_rest_ || level_in_at_once_ || hold_through_level_in_ ||
                     in_.terrain.near_side.slope_deg() > kEarlyLevelInSlopeDeg;
  return early ? 0.0 : max(0.0, march_back(p, level_from_s_, level_in_seconds_));
}

double Planner::march_fwd(const Plan &p, double s, double seconds) const {
  double time = 0.0;
  int k = index(s);
  while (k < num_s_ - 1 && time < seconds) {
    const double dt = ds_ / max(kMinTimingSpeed, 0.5 * (p.v[k] + p.v[k + 1]));
    if (time + dt >= seconds) {
      return s_at(k) + ds_ * (seconds - time) / dt;
    }
    time += dt;
    ++k;
  }
  return s_at(k);
}

double Planner::leg_x_at(int leg, const Plan &p, int k, bool landed) const {
  if (m_.is_centre(leg)) {
    return p.x[m_.side(leg)][k];
  }
  // A corner's fore/aft at the height it holds there: on the plane it stands on at the planned
  // chassis height (before any is planned, at the height it stood at when the plan began).
  if (!p.built) {
    return in_.legs[leg].measured.x();
  }
  double x = in_.legs[leg].measured.x();
  for (int pass = 0; pass < 2; ++pass) {
    x = m_.corner_x(leg, m_.support_z(leg, m_.wheel_xy(leg, s_at(k), x), landed) - p.b[k]);
  }
  return x;
}

double Planner::profile_z(int leg, double s, const Plan &p) const {
  // A lifted wheel's clearance where it is at travel S: a corner at the
  // fore/aft its carry height puts it (the plan's chassis height there).
  const int k = index(s);
  double x = m_.is_centre(leg) ? p.x[m_.side(leg)][k] : in_.legs[leg].measured.x();
  double need = m_.clearance_z(leg, m_.wheel_xy(leg, s, x));
  if (!m_.is_centre(leg) && p.built) {
    for (int pass = 0; pass < 2; ++pass) {
      const Vec2d r = m_.reach(leg, x);
      x = m_.corner_x(leg, clamp(need - p.b[k], r.x(), r.y()));
      need = m_.clearance_z(leg, m_.wheel_xy(leg, s, x));
    }
  }
  return need;
}

void Planner::compute_geometry(Plan &p) const {
  const double started = clock_seconds();
  for (int i = 0; i < n_; ++i) {
    LegGeom &g = p.geom[i];
    g = LegGeom();
    // Where it reaches its window, and leaves it, at the fore/aft its leg
    // holds there.
    g.k_up = num_s_ - 1;
    g.k_down = num_s_ - 1;
    for (int k = 0; k < num_s_; ++k) {
      if (m_.distance_past(i, s_at(k), leg_x_at(i, p, k, false)) >= d_up_[i]) {
        g.k_up = k;
        break;
      }
    }
    for (int k = g.k_up; k < num_s_; ++k) {
      if (m_.distance_past(i, s_at(k), leg_x_at(i, p, k, true)) >= d_down_[i]) {
        g.k_down = k;
        break;
      }
    }
    const int reach = ceil_to_int(3.0 * m_.radius(i) / ds_) + 2;
    g.prof.k0 = max(0, g.k_up - reach);
    const int kb = min(num_s_ - 1, g.k_down + reach);
    g.prof.z.resize(kb - g.prof.k0 + 1);
    for (int k = g.prof.k0; k <= kb; ++k) {
      g.prof.z[k - g.prof.k0] = profile_z(i, s_at(k), p);
    }
    const double s_up = s_at(g.k_up), s_land = s_at(g.k_down);
    g.z_plant = m_.support_z(i, m_.wheel_xy(i, s_up, leg_x_at(i, p, g.k_up, false)), false);
    g.z_land = m_.support_z(i, m_.wheel_xy(i, s_land, leg_x_at(i, p, g.k_down, true)), true);
    g.z_top = max(g.z_plant, g.prof.max_over(s_up, s_land, ds_));
    g.s_drop_from = s_land;
    // A crank that may turn only so fast: no faster on average over the move than turns it from
    // where it starts to where it ends (a corner's 4-bar table, at the chassis height planned
    // there).
    const double leg_speed = max(1.0, static_cast<double>(t_.leg_speed));
    const double crank_rate = in_.legs[i].max_crank_rate_rad_s;
    g.speed_up = g.speed_down = leg_speed;
    if (crank_rate > 0.0 && !m_.is_centre(i)) {
      const double b_up = b_guess_at(p, g.k_up), b_down = b_guess_at(p, g.k_down);
      const double turn_up =
          abs(m_.corner_crank(i, g.z_top - b_up) - m_.corner_crank(i, g.z_plant - b_up));
      const double turn_down =
          abs(m_.corner_crank(i, g.z_top - b_down) - m_.corner_crank(i, g.z_land - b_down));
      if (turn_up > 1e-9) {
        g.speed_up = min(leg_speed, max(0.1, (g.z_top - g.z_plant) * crank_rate / turn_up));
      }
      if (turn_down > 1e-9) {
        g.speed_down = min(leg_speed, max(0.1, abs(g.z_top - g.z_land) * crank_rate / turn_down));
      }
    }
    double z_max = g.prof.at(s_land, ds_);
    for (double s = s_land; s >= s_land - 2.5 * m_.radius(i); s -= ds_) {
      const double z = g.prof.at(s, ds_);
      if (z > z_max + 1e-6) {
        z_max = z;
        g.s_drop_from = s;
      }
    }
    const double head[10] = {static_cast<double>(i),
                             static_cast<double>(g.k_up),
                             static_cast<double>(g.k_down),
                             static_cast<double>(g.prof.k0),
                             g.z_plant,
                             g.z_land,
                             g.z_top,
                             g.s_drop_from,
                             g.speed_up,
                             g.speed_down};
    g.key = hash64(g.prof.z.data(), g.prof.z.size() * sizeof(double), hash64(head, sizeof(head)));
  }
  time_geometry_ += clock_seconds() - started;
}

std::uint32_t Planner::held_from_start_mask(const Plan &p) const {
  std::uint32_t mask = 0;
  for (int i = 0; i < n_ && i < count(p.wheels); ++i) {
    mask |= (p.wheels[i].held_from_start ? 1u : 0u) << i;
  }
  return mask;
}

void Planner::compute_static(Plan &p) const {
  // Standing still: which wheels are up at each sample, which down on the
  // far side, and whether the robot stands so.
  const double started = clock_seconds();
  const int k0 = index(level_from_s_);
  compute_static_masks(p);
  for (int k = k0; k < num_s_; ++k) {
    const bool ok = stands(p, query(p, k, p.static_air[k], p.static_far[k]), b_guess_at(p, k));
    p.static_ok[k] = ok ? 1 : 0;
  }
  time_geometry_ += clock_seconds() - started;
}

void Planner::compute_static_masks(Plan &p) const {
  for (int k = 0; k < num_s_; ++k) {
    std::uint32_t air = 0, far_side = 0;
    for (int i = 0; i < n_; ++i) {
      const bool held = p.wheels[i].held_from_start;
      if ((k >= p.geom[i].k_up || held) && k < p.geom[i].k_down) {
        air |= 1u << i;
      } else if (k >= p.geom[i].k_down) {
        far_side |= 1u << i;
      }
    }
    p.static_air[k] = air;
    p.static_far[k] = far_side;
    p.static_ok[k] = 1;
  }
}

double Planner::lift_lead(const LegGeom &g, double v) const {
  const int key = round_to_int(v / kTimingSpeedStep);
  const std::uint64_t memo =
      g.key ^ (static_cast<std::uint64_t>(static_cast<std::uint32_t>(key)) * 0x9E3779B97F4A7C15ull);
  if (const double *found = find_in(lift_memo_, memo)) {
    return *found;
  }
  if (const double *found = parent_ ? find_in(parent_->lift_memo_, memo) : nullptr) {
    return *found;
  }
  v = key * kTimingSpeedStep;
  const double lead = lift_lead_at(
      g, v, g.speed_up > 0.0 ? g.speed_up : max(1.0, static_cast<double>(t_.leg_speed)));
  lift_memo_[memo] = lead;
  return lead;
}

double Planner::lift_lead_at(const LegGeom &g, double v, double speed) const {
  // The wheel stands on its surface, its centre at ZPlant; lifted, it must be over its clearance
  // profile from its window on. Its command rises to the most that profile asks over the window (a
  // trapezoid at Speed and leg_acceleration) and the wheel follows it a servo lag behind. How long
  // before reaching the window must the lift begin?
  const double tau = max(1e-3, static_cast<double>(t_.servo_lag_seconds));
  const double accel = max(1.0, static_cast<double>(t_.leg_acceleration));
  const double s_up = s_at(g.k_up), s_land = s_at(g.k_down);
  double lead = kLegSettleSeconds;
  if (g.z_top > g.z_plant) {
    auto clears = [&](double l) {
      double c = g.z_plant, cv = 0.0, h = g.z_plant;
      for (double t = 0.0; t < l + 6.0; t += kSimDt) {
        track_step(c, cv, g.z_top, speed, accel, kSimDt);
        h += (c - h) * min(1.0, kSimDt / tau);
        if (t + 1e-9 >= l) {
          const double s = s_up + v * (t - l);
          const double need = g.prof.at(min(s, s_land), ds_) - kProfileToleranceCm;
          if (h < need) {
            return false;
          }
          if (s > s_land || h >= g.z_top - kProfileToleranceCm || v < kMinTimingSpeed) {
            // Past the window, or at the top (it stays there), or
            // standing still at the window's edge, up in time.
            return true;
          }
        }
      }
      return true;
    };
    double lo = 0.0, hi = 0.5;
    while (!clears(hi) && hi < 8.0) {
      lo = hi;
      hi *= 2.0;
    }
    for (int n = 0; n < 10; ++n) {
      const double mid = 0.5 * (lo + hi);
      (clears(mid) ? hi : lo) = mid;
    }
    lead = hi + kLegSettleSeconds;
  }
  return lead;
}

double Planner::slowest_lift_speed(const LegGeom &g, double v, double lead) const {
  const double fast = g.speed_up > 0.0 ? g.speed_up : max(1.0, static_cast<double>(t_.leg_speed));
  double lo = min(kMinEasedLiftSpeed, fast), hi = fast;
  if (lift_lead_at(g, v, lo) <= lead) {
    return lo;
  }
  if (lift_lead_at(g, v, hi) > lead) {
    return hi;
  }
  // The lead falls as the speed rises: the slowest that fits.
  for (int n = 0; n < 12; ++n) {
    const double mid = 0.5 * (lo + hi);
    (lift_lead_at(g, v, mid) <= lead ? hi : lo) = mid;
  }
  return hi;
}

double Planner::plant_time(int leg, const LegGeom &g, double v) const {
  // From over its profile to down on the far surface: the command tracks the profile a look ahead
  // (it may come down as the terrain under the wheel falls away) until the wheel may land, then
  // goes to the landing height; the wheel follows a lag behind. Seconds from the window's end until
  // it touches, and settles.
  const int key = round_to_int(v / kTimingSpeedStep);
  const std::uint64_t memo =
      g.key ^ (static_cast<std::uint64_t>(static_cast<std::uint32_t>(key)) * 0x9E3779B97F4A7C15ull);
  if (const double *found = find_in(plant_memo_, memo)) {
    return *found;
  }
  if (const double *found = parent_ ? find_in(parent_->plant_memo_, memo) : nullptr) {
    return *found;
  }
  v = key * kTimingSpeedStep;
  const double tau = max(1e-3, static_cast<double>(t_.servo_lag_seconds));
  const double speed =
      g.speed_down > 0.0 ? g.speed_down : max(1.0, static_cast<double>(t_.leg_speed));
  const double accel = max(1.0, static_cast<double>(t_.leg_acceleration));
  const double s_land = s_at(g.k_down);
  const double touch = g.z_land + m_.preload(leg);
  const bool moving = v >= kMinTimingSpeed;
  const double s_start = moving ? g.s_drop_from : s_land;
  const double t_land = moving ? (s_land - s_start) / v : 0.0;
  double c = g.prof.at(s_start, ds_), cv = 0.0, h = c;
  double out = 8.0;
  for (double t = 0.0; t < t_land + 8.0; t += kSimDt) {
    const double s = s_start + (moving ? v * t : 0.0);
    const double target =
        t < t_land ? max(g.z_land, g.prof.max_over(s, min(s_land, s + v * kSwingLookSeconds), ds_))
                   : g.z_land;
    // Slowed near the ground as the executor sets it down (touchdown_speed).
    track_step(c, cv, target, min(speed, touchdown_speed_cap(c - touch, t_)), accel, kSimDt);
    h += (c - h) * min(1.0, kSimDt / tau);
    if (t >= t_land && h <= touch + 0.05) {
      out = max(0.0, t - t_land) + kLegSettleSeconds;
      break;
    }
  }
  plant_memo_[memo] = out;
  return out;
}

void Planner::compute_timing(Plan &p) const {
  for (int i = 0; i < n_; ++i) {
    const LegGeom &g = p.geom[i];
    WheelPlan &w = p.wheels[i];
    w.leg = i;
    w.d_up = d_up_[i];
    w.d_down = d_down_[i];
    w.eps = eps_[i];
    w.lambda = lambda_[i];
    w.from_plane = 0;
    w.to_plane = 1;
    w.s_clear = s_at(g.k_up);
    w.s_land = s_at(g.k_down);
    // Timed at the fastest the robot goes while the wheel is over its window (from where its drop
    // begins, for the landing): the faster it goes, the sooner the wheel meets the face and the
    // less time it has to come down before the landing.
    double v_up = 0.0, v_drop = 0.0;
    for (int k = g.k_up; k <= g.k_down; ++k) {
      v_up = max(v_up, p.v[k]);
    }
    for (int k = index(g.s_drop_from); k <= g.k_down; ++k) {
      v_drop = max(v_drop, p.v[k]);
    }
    // With braking_deceleration set: begun before the robot comes within its braking cap's distance
    // of the window with the wheel still down. The executor caps the speed there as if the lift
    // might not happen, and a lift timed only to be clear by the window has it brake every
    // hand-off.
    w.t_lift = lift_lead(g, v_up);
    if (t_.braking_deceleration > 0.0f) {
      w.t_lift = max(w.t_lift, brake_lead_seconds(v_up, kDriveLagSeconds, t_));
    }
    w.t_lift_min = w.t_lift;
    w.t_ease = 0.0;
    w.lift_speed = 0.0;
    w.t_plant = plant_time(i, g, v_drop);
    w.t_load = kLoadSeconds;
    w.s_lift_start = march_back(p, w.s_clear, w.t_lift);
    w.s_down = march_fwd(p, w.s_land, w.t_plant);
    w.s_loaded = march_fwd(p, w.s_down, kLoadSeconds);
    // A corner the drive stance holds up stays up when its lift would come soon after the level-in
    // anyway (Curb.HeldCornerLeadSeconds: soon at the speed it comes in at, too).
    w.held_from_start =
        in_.legs[i].off_ground && !m_.is_centre(i) &&
        w.s_lift_start <=
            level_from_s_ + max(kHeldCornerLeadCm, held_corner_speed_lead_cm(in_.entry_speed_cm_s));
    if (w.held_from_start) {
      w.s_lift_start = 0.0;
    }
  }
  compute_air_masks(p);
}

void Planner::compute_air_masks(Plan &p) const {
  // A sample stands for the half sample either side of it: a wheel off the ground anywhere in that
  // is off the ground there (so that a lift and a landing a fraction of a sample apart are not
  // missed between samples).
  const double pad = 0.5 * ds_;
  // (A centre wheel carrying for its rear's lift once down: from its
  // touchdown a half sample on, the other way about from Touch's pad.)
  const bool carries = touch_lift();
  p.carry.assign(num_s_, 0);
  for (int k = 0; k < num_s_; ++k) {
    const double s = s_at(k);
    std::uint32_t air = 0, far_side = 0, touch = 0, carry = 0;
    for (int i = 0; i < n_; ++i) {
      const WheelPlan &w = p.wheels[i];
      if (s + pad >= w.s_lift_start && s - pad < w.s_loaded) {
        air |= 1u << i;
        touch |= (s + pad >= w.s_down ? 1u : 0u) << i;
        carry |= (carries && m_.is_centre(i) && s - pad >= w.s_down ? 1u : 0u) << i;
      } else if (s - pad >= w.s_loaded) {
        far_side |= 1u << i;
      }
    }
    p.air[k] = air;
    p.far_side[k] = far_side;
    p.touch[k] = touch;
    p.carry[k] = carry;
  }
}

double Planner::seconds_between(const Plan &p, int ka, int kb) const {
  double seconds = 0.0;
  for (int k = max(0, ka); k < kb && k + 1 < num_s_; ++k) {
    seconds += step_seconds(p, k + 1) + dwell_seconds(p, k);
  }
  return seconds;
}

bool Planner::fix_seat(Plan &p) const {
  // The seat as it can follow the plan's: from where the crossing begins with it, toward each
  // sample's chosen fore/aft no faster than it shifts at the planned speed -- the plan's seat jumps
  // where its home changes, the seat takes its time getting there.
  p.seat_fix.clear();
  const ModelSeat &seat = in_.model.seat;
  if (!seat.has || !seat.shifts() || seat.shift_speed_cm_s <= 0.0 || count(p.seat_x) != num_s_ ||
      count(p.v) != num_s_) {
    return false;
  }
  const int k0 = clamp(index(level_from_s_), 0, num_s_ - 1);
  p.seat_fix.resize(num_s_);
  double x = p.seat_x[k0];
  for (int k = 0; k < num_s_; ++k) {
    if (k > k0) {
      const double v = max(kMinTimingSpeed, max(p.v[k], p.v[k - 1]));
      x += clamp(p.seat_x[k] - x, -ds_ * seat_shift_speed(true) / v,
                 ds_ * seat_shift_speed(false) / v);
    }
    p.seat_fix[k] = x;
  }
  return true;
}

bool Planner::plan_seat(Plan &p) const {
  // With the drive under the seat's forward shifts where that verifies:
  // it times the crossing as the executor runs it.
  if (seat_drive_on() && in_.model.seat.fore_slow_down_cm_s > 0.0) {
    Plan driven = p;
    if (plan_seat_pass(driven, true)) {
      p = std::move(driven);
      return true;
    }
    tried_.push_back(
        text("%s: the seat with the drive under its shifts did not plan (%s); planned without",
             p.name, driven.fail_why.empty() ? "its rounds did not settle" : driven.fail_why));
  }
  return plan_seat_pass(p, false);
}

void Planner::drive_seat_path(const Plan &p, int k0, double x0, std::span<const double> lo,
                              std::span<const double> hi, std::vector<double> &out_path,
                              std::vector<double> &out_fore) const {
  // The seat toward each choice at up to shift_speed_cm_s, its speed changed
  // no faster than shift_accel_cm_s2 and slowed in time to stop at the choice
  // -- as the executor moves it -- over time at the drive's speed: under a
  // forward shift the executor slows the base by the seat's speed, by up
  // to fore_slow_down_cm_s and no lower than the floor (Executor::tick).
  // The speed the drive is slowed from is the plan's without that (the
  // last round's slowing is not slowed again).
  const ModelSeat &seat = in_.model.seat;
  const std::vector<double> &v_plan = count(p.v_no_fore) == num_s_ ? p.v_no_fore : p.v;
  const double fast = seat_shift_speed(false), fast_aft = seat_shift_speed(true);
  const double accel = seat.shift_accel_cm_s2;
  auto drive = [&](double v, double rate) {
    return rate > 0.0 ? min(v, max(floor_, cruise_ - min(rate, seat.fore_slow_down_cm_s))) : v;
  };
  out_path.assign(num_s_, x0);
  out_fore.assign(num_s_, kNoCap);
  double rate = 0.0;
  for (int k = k0 + 1; k < num_s_; ++k) {
    const double prev = out_path[k - 1];
    const double v = max(kMinTimingSpeed, max(v_plan[k], v_plan[k - 1]));
    // (A planned stop's dwell at k - 1 lies between it and k.)
    const double dt = ds_ / max(kMinTimingSpeed, drive(v, rate)) + dwell_seconds(p, k - 1);
    const double togo = p.seat_x[k] - prev;
    double next = prev + clamp(togo, -fast_aft * dt, fast * dt);
    if (accel > 0.0) {
      const double goal =
          sign(togo) * min(togo < 0.0 ? fast_aft : fast, sqrt(2.0 * accel * abs(togo)));
      const double r = rate + clamp(goal - rate, -accel * dt, accel * dt);
      next = r * togo >= 0.0 && abs(r * dt) >= abs(togo) ? p.seat_x[k] : prev + r * dt;
    }
    // Within the bands to come, and the seat's own speed.
    const double l = max(lo[k], prev - fast_aft * dt);
    const double h = min(hi[k], prev + fast * dt);
    next = clamp(next, l, max(l, h));
    rate = (next - prev) / dt;
    out_path[k] = next;
    if (rate > 1e-6) {
      out_fore[k] = drive(cruise_, rate);
    }
  }
}

bool Planner::plan_seat_pass(Plan &p, bool drive) const {
  // The seat as it can follow the free seat's choices -- toward where each instant wants it, no
  // faster than shift_speed_cm_s at the planned speed, never ahead of it: forward once the fronts
  // are across, aft again once every wheel is, as the crossing's seat policy has it -- and no
  // further along any move than it can come back from in time for the samples after (each sample's
  // seat_band, the fore/aft the robot stands with there). Where two samples' bands are nearer in
  // time than the seat can shift between them, that stretch is slowed (seat_cap) and the speed,
  // heights and bands found again. Moving the seat early instead, to arrive with each choice, took
  // the margin to its limit with the fronts in the air and brought the mass back while the last
  // axle was still up: both tipped or turned the robot in simulation.
  const ModelSeat &seat = in_.model.seat;
  p.seat_planned = false;
  if (!seat.has || !seat.shifts() || seat.shift_speed_cm_s <= 0.0 || count(p.seat_x) != num_s_ ||
      count(p.seat_band) != num_s_ || count(p.seat_cap) != num_s_ || count(p.v) != num_s_) {
    return false;
  }
  const int k0 = clamp(index(level_from_s_), 0, num_s_ - 1);
  auto reverify = [&](bool with_seat) {
    for (Fail &f : p.fail) {
      if (f == Fail::VERIFY) {
        f = Fail::NONE;
      }
    }
    p.why_at.clear();
    p.fail_why.clear();
    if (!with_seat) {
      p.seat_fix.clear();
    }
    verify_plan(p);
    p.first_fail = first_fail_of(p);
    return is_ok(p);
  };
  // The bands and choices are the free seat's at these speeds.
  if (!reverify(false)) {
    return false;
  }
  int drive_rounds = 0;
  for (int round = 0; round < kSeatPathRounds + (drive ? kSeatDriveRounds : 0) && !stopped();
       ++round) {
    // How far the seat may move from sample k - 1 to k.
    // (Forward, Step; aft, step_aft: seat_shift_speed.)
    std::vector<double> step, step_aft;
    step.assign(num_s_, 0.0);
    step_aft.assign(num_s_, 0.0);
    for (int k = k0 + 1; k < num_s_; ++k) {
      const double v = max(kMinTimingSpeed, max(p.v[k], p.v[k - 1]));
      step[k] = seat_shift_speed(false) * (ds_ / v + dwell_seconds(p, k - 1));
      step_aft[k] = seat_shift_speed(true) * (ds_ / v + dwell_seconds(p, k - 1));
    }
    // Backward: where the seat must be at each sample to make its own band
    // and every later one's, and which sample's band sets each bound.
    const double open = 1e9;
    std::vector<double> lo, hi;
    std::vector<int> lo_by, hi_by;
    lo.assign(num_s_, -open);
    hi.assign(num_s_, open);
    lo_by.assign(num_s_, kNone);
    hi_by.assign(num_s_, kNone);
    for (int k = num_s_ - 1; k >= k0; --k) {
      const Vec2d &b = p.seat_band[k];
      if (b.x() <= b.y()) {
        lo[k] = b.x();
        hi[k] = b.y();
        lo_by[k] = hi_by[k] = k;
      }
      if (k + 1 < num_s_) {
        if (lo[k + 1] - step[k + 1] > lo[k]) {
          lo[k] = lo[k + 1] - step[k + 1];
          lo_by[k] = lo_by[k + 1];
        }
        if (hi[k + 1] + step_aft[k + 1] < hi[k]) {
          hi[k] = hi[k + 1] + step_aft[k + 1];
          hi_by[k] = hi_by[k + 1];
        }
      }
    }
    // Where the seat starts, and the first sample whose bounds cross.
    const double x0 = p.seat_x[k0];
    int bad = kNone;
    for (int k = k0; k < num_s_ && bad == kNone; ++k) {
      if (lo[k] > hi[k] + 1e-6) {
        bad = k;
      }
    }
    const bool start_out = bad == kNone && (x0 < lo[k0] - 1e-6 || x0 > hi[k0] + 1e-6);
    if (bad == kNone && !start_out) {
      // Forward: toward each choice, within the shift and the bounds.
      std::vector<double> path;
      if (drive) {
        // The seat as the executor moves it, and the drive under it. Timed again at that drive
        // until it settles: the lifts after the fronts' landing take less of the travel, the
        // landing more, and the seat waits for the landing.
        std::vector<double> fore;
        drive_seat_path(p, k0, x0, lo, hi, path, fore);
        bool settled = true;
        double change = 0.0, least = cruise_;
        int ka = kNone, kb = kNone;
        for (int k = 0; k < num_s_; ++k) {
          const double d = abs(min(fore[k], cruise_) - min(p.fore_cap[k], cruise_));
          settled = settled && d <= kSeatDriveSettledCmS;
          change = max(change, d);
          if (fore[k] < kNoCap) {
            ka = ka == kNone ? k : ka;
            kb = k;
            least = min(least, fore[k]);
          }
        }
        if (plan_debug()) {
          tried_.push_back(
              text("%s: the seat with the drive under it, round %d: the seat forward from %.0f to "
                   "%.0f cm, the drive down to %.1f cm/s; %.1f cm/s off the last round's",
                   p.name, drive_rounds, ka == kNone ? 0.0 : s_at(ka), kb == kNone ? 0.0 : s_at(kb),
                   least, change));
        }
        if (!settled) {
          // Timed at this round's drive: with rounds to go, the seat found again at it; on the
          // last, this seat kept where it verifies at it (the rounds can swing a sample or two
          // about where the seat sets off).
          p.fore_cap = std::move(fore);
          speed_envelope(p);
          p.height_ok = height_path(p);
          if (++drive_rounds < kSeatDriveRounds) {
            if (!reverify(false)) {
              return false;
            }
            continue;
          }
        }
      } else {
        path.assign(num_s_, x0);
        for (int k = k0 + 1; k < num_s_; ++k) {
          const double prev = path[k - 1];
          const double l = max(lo[k], prev - step_aft[k]);
          const double h = min(hi[k], prev + step[k]);
          path[k] = clamp(prev + clamp(p.seat_x[k] - prev, -step_aft[k], step[k]), l, max(l, h));
        }
      }
      p.seat_end_x = p.seat_x[num_s_ - 1];
      p.seat_fix = std::move(path);
      if (!reverify(true)) {
        p.seat_fix.clear();
        return false;
      }
      p.seat_planned = true;
      // The seat's own slowing (seat_cap) gives it the time to shift between two bands; with the
      // drive under it the seat gets there sooner (or shifts before the stretch at all), and where
      // it stands still the drive need not wait for it: released where the plan still verifies.
      if (drive) {
        const std::vector<double> kept = p.seat_cap;
        bool released = false;
        for (int k = k0 + 1; k < num_s_; ++k) {
          const bool still = abs(p.seat_fix[k] - p.seat_fix[k - 1]) <= 1e-3 &&
                             (k + 1 >= num_s_ || abs(p.seat_fix[k + 1] - p.seat_fix[k]) <= 1e-3);
          if (p.seat_cap[k] < kNoCap && still) {
            p.seat_cap[k] = kNoCap;
            released = true;
          }
        }
        if (released) {
          speed_envelope(p);
          p.height_ok = height_path(p);
          if (!reverify(true)) {
            p.seat_cap = kept;
            speed_envelope(p);
            p.height_ok = height_path(p);
            if (!reverify(true)) {
              p.seat_fix.clear();
              p.seat_planned = false;
              return false;
            }
          }
        }
      }
      return true;
    }
    // Two bands too near in time for the seat to shift between them (or the start and a band): the
    // one that holds it forward of From, the other aft of To, the stretch between slowed so that it
    // can.
    int ka = k0, kb = k0;
    double from = x0, to = x0;
    if (start_out) {
      const bool below = x0 < lo[k0];
      ka = k0;
      kb = below ? lo_by[k0] : hi_by[k0];
      from = x0;
      to = below ? lo[kb] : hi[kb];
    } else {
      const int a = lo_by[bad], b = hi_by[bad];
      if (a == kNone || b == kNone) {
        return false;
      }
      ka = min(a, b);
      kb = max(a, b);
      from = p.seat_band[b].y();
      to = p.seat_band[a].x();
    }
    const double dist = abs(to - from);
    if (kb <= ka || dist <= 1e-6) {
      return false;
    }
    double dwell = 0.0;
    for (int k = ka; k < kb; ++k) {
      dwell += dwell_seconds(p, k);
    }
    const double run = (kb - ka) * ds_;
    const double seconds = dist / seat_shift_speed(to < from) - dwell;
    if (seconds <= 1e-6) {
      return false;
    }
    const double cap = 0.95 * run / seconds;
    bool new_ = false;
    for (int k = ka; k <= kb; ++k) {
      if (p.seat_cap[k] > cap + 1e-6) {
        p.seat_cap[k] = cap;
        new_ = true;
      }
    }
    if (!new_) {
      return false;
    }
    tried_.push_back(text("%s: the seat's shift (%.1f cm, %+.1f to %+.1f, between %.0f and %.0f "
                          "cm) slows them to %.1f cm/s",
                          p.name, dist, from, to, s_at(ka), s_at(kb), cap));
    speed_envelope(p);
    p.height_ok = height_path(p);
    if (!reverify(false)) {
      return false;
    }
  }
  return false;
}

bool Planner::ease_lifts(Plan &p) const {
  const double max_ease = static_cast<double>(t_.lift_ease_seconds);
  if (max_ease <= 0.0 || count(p.wheels) != n_ || count(p.geom) != n_ || count(p.air) != num_s_) {
    return false;
  }
  // Whether the robot stands with a lift moved earlier is asked with the seat where it can be by
  // then, not where the instant would put it: the seat swung forward once the fronts carry takes a
  // second or more to get there, and a lift eased onto its arrival was refused by the measured
  // margin at the executor.
  const bool planned = p.seat_planned && count(p.seat_fix) == num_s_;
  if (!planned) {
    fix_seat(p);
  }
  const OnExit at_end([&] {
    if (!planned) {
      p.seat_fix.clear();
    }
  });
  const int k0 = index(level_from_s_);
  // In the order they lift: an eased lift is in the masks the next is
  // checked against.
  std::vector<int> order;
  for (int i = 0; i < n_; ++i) {
    order.push_back(i);
  }
  sort(order, [&p](int a, int b) { return p.wheels[a].s_lift_start < p.wheels[b].s_lift_start; });
  bool any = false;
  for (const int i : order) {
    WheelPlan &w = p.wheels[i];
    const LegGeom &g = p.geom[i];
    if (w.held_from_start || g.z_top <= g.z_plant + 1e-6 || w.s_lift_start <= level_from_s_) {
      continue;
    }
    const int k_start = index(w.s_lift_start);
    // No earlier than: the level-in's end (and the room the executor brakes it short of the first
    // lift by); the loads of the wheels its lift waits on (those landing before it with which, both
    // up, the robot would not stand: Output's must-be-down set); and max_ease before its start.
    double s_min = max(level_from_s_ + kEaseLevelInPadCm, march_back(p, w.s_lift_start, max_ease));
    for (int j = 0; j < n_; ++j) {
      const WheelPlan &wj = p.wheels[j];
      // (A rear corner's side's centre wheel, with
      // Curb.RearLiftAtCentreTouchdown: its touchdown.)
      const bool touch_pair =
          touch_lift() && m_.is_centre(j) && (rear_mask_[m_.side(j)] & (1u << i)) != 0;
      const double j_down = touch_pair ? wj.s_down : wj.s_loaded;
      if (j == i || j_down > w.s_lift_start) {
        continue;
      }
      const std::uint32_t set = p.air[k_start] | (1u << i) | (1u << j);
      const std::uint32_t far_side = p.far_side[k_start] & ~(1u << j);
      if (!stands(p, query(p, k_start, set, far_side, 1u << j), b_guess_at(p, k_start))) {
        s_min = max(s_min, j_down + kEventPadCm);
      }
    }
    // Back from its start, sample by sample, while the robot stands with it
    // up as well.
    int ke = k_start;
    for (int k = k_start - 1; k > k0 && s_at(k) >= s_min - 1e-9; --k) {
      const std::uint32_t air = p.air[k] | (1u << i);
      const InstantQuery qk = query(p, k, air, p.far_side[k]);
      if (is_forbidden_set(in_.model, qk.airborne, m_.is_climb()) ||
          !stands(p, qk, b_guess_at(p, k))) {
        break;
      }
      ke = k;
    }
    if (ke >= k_start) {
      continue;
    }
    double v_up = 0.0;
    for (int k = g.k_up; k <= g.k_down && k < num_s_; ++k) {
      v_up = max(v_up, p.v[k]);
    }
    // The lead from there, the slowest rise that still clears the window with it -- and, where that
    // rise is the least allowed, only the lead it needs.
    const double lead = seconds_between(p, ke, index(w.s_clear));
    const double speed = slowest_lift_speed(g, v_up, lead);
    double need = lift_lead_at(g, v_up, speed);
    if (t_.braking_deceleration > 0.0f) {
      need = max(need, brake_lead_seconds(v_up, kDriveLagSeconds, t_));
    }
    double se = s_at(ke), tl = lead;
    if (need < lead - 1e-6) {
      se = max(se, march_back(p, w.s_clear, need));
      tl = need;
    }
    if (se >= w.s_lift_start - 0.5 * ds_) {
      continue;
    }
    w.t_ease = tl - w.t_lift_min;
    w.t_lift = tl;
    w.s_lift_start = se;
    w.lift_speed = speed;
    // A corner carried up in the drive stance whose eased lift begins at the level-in's end stays
    // up through it rather than being set down there and lifted again (Curb.HeldCornerLeadSeconds:
    // or soon after it at the speed it comes in at, as compute_timing holds one -- where the robot
    // stands with it up all the way from the level-in's end: the walk back above may have stopped
    // at SMin, short of there).
    const bool near_side = se <= level_from_s_ + kEaseLevelInPadCm + ds_;
    bool soon = !near_side && se <= level_from_s_ + held_corner_speed_lead_cm(in_.entry_speed_cm_s);
    for (int k = index(level_from_s_); soon && k < ke; ++k) {
      const InstantQuery qk = query(p, k, p.air[k] | (1u << i), p.far_side[k]);
      soon = !is_forbidden_set(in_.model, qk.airborne, m_.is_climb()) &&
             stands(p, qk, b_guess_at(p, k));
    }
    if (in_.legs[i].off_ground && !m_.is_centre(i) && (near_side || soon)) {
      w.held_from_start = true;
      w.s_lift_start = 0.0;
      w.lift_speed = 0.0;
    }
    compute_air_masks(p);
    any = true;
  }
  if (any) {
    compute_static(p);
  }
  return any;
}

void Planner::output_eased(const Plan &plan, PlanClass plan_class, CurbSchedule &out) const {
  const double started = clock_seconds();
  const OnExit at_end2([&] { time_output_ += clock_seconds() - started; });
  // The seat planned at its own speed, where a path verifies; else each instant's own choice, as
  // before. (A plan the level search weighed with its seat has it already, or has none to plan.)
  Plan seated;
  if (!plan.seat_weighed && (plan_class == PlanClass::LEVEL || plan_class == PlanClass::TILT) &&
      seat_path_on() && in_.model.seat.shifts()) {
    seated = plan;
    if (!plan_seat(seated)) {
      seated = Plan();
    }
  }
  const Plan &p = seated.seat_planned ? seated : plan;
  if (plan_class != PlanClass::REFUSED && t_.lift_ease_seconds > 0.0f) {
    Plan e = p;
    if (ease_lifts(e)) {
      for (Fail &f : e.fail) {
        f = Fail::NONE;
      }
      e.why_at.clear();
      e.fail_why.clear();
      e.height_ok = height_path(e);
      verify_plan(e);
      e.first_fail = first_fail_of(e);
      if (is_ok(e)) {
        output(e, plan_class, out);
        return;
      }
    }
  }
  output(p, plan_class, out);
}

InstantQuery Planner::query(const Plan &p, int k, std::uint32_t air, std::uint32_t far_side,
                            std::uint32_t no_carry) const {
  InstantQuery q;
  q.s = s_at(k);
  q.pitch_deg = p.pitch[k];
  q.roll_deg = p.roll[k];
  q.airborne = air;
  q.on_far = far_side;
  q.touching = (has(p.touch, k) ? p.touch[k] : 0u) & air;
  for (int side = 0; side < 2; ++side) {
    if (centre_[side] != kNone) {
      q.x[centre_[side]] = p.x[side][k];
    }
  }
  if (has(p.seat_fix, k)) {
    q.seat_x = p.seat_fix[k];
  }
  // A centre wheel down, not yet loaded, carrying for its side's rear
  // corner's lift (Curb.RearLiftAtCentreTouchdown).
  if (has(p.carry, k) && (p.carry[k] & ~no_carry) != 0) {
    carry_touching_centres(m_, q, p.carry[k] & ~no_carry);
  }
  return q;
}

std::uint64_t Planner::instant_key(const InstantQuery &q, double b_guess) const {
  // Everything the instant depends on, exactly: its travel, attitude, sets, the centre wheels'
  // fore/aft, the chassis height it is guessed at and the seat, where it is held. (Exactly, not
  // rounded: the memo is the planner's, shared by every plan it makes, and two instants a rounding
  // apart could answer differently -- the plan kept would then hang on which plan asked first.)
  double key[9] = {q.s,
                   q.pitch_deg,
                   q.roll_deg,
                   static_cast<double>((static_cast<std::uint64_t>(q.airborne) << 16) |
                                       (static_cast<std::uint64_t>(q.on_far) << 8) | q.touching),
                   0.0,
                   0.0,
                   b_guess,
                   is_seat_free(q.seat_x) ? -1e300 : q.seat_x,
                   static_cast<double>(q.carried)};
  for (int side = 0; side < 2; ++side) {
    key[4 + side] = centre_[side] != kNone ? q.x[centre_[side]] : 0.0;
  }
  return hash64(key, sizeof(key));
}

bool Planner::stands(const Plan &, const InstantQuery &q, double b_guess) const {
  const std::uint64_t hash = instant_key(q, b_guess);
  if (const bool *found = find_in(stand_memo_, hash)) {
    return *found;
  }
  if (const bool *found = parent_ ? find_in(parent_->stand_memo_, hash) : nullptr) {
    return *found;
  }
  const bool ok = feasible(q, b_guess);
  stand_memo_[hash] = ok;
  return ok;
}

bool Planner::feasible(const InstantQuery &q, double b_guess, InstantResult *out) const {
  ++count_feasible_;
  ++work_;
  InstantResult r = m_.evaluate(q, b_guess);
  // The corners' fore/aft were taken at the guess; where the corridor that
  // gives sits well away from it, take them again at its middle.
  for (int again = 0; again < 2 && r.lo <= r.hi && abs(r.b - b_guess) > 0.5; ++again) {
    const bool ok0 =
        r.hi - r.lo >= t_.min_corridor_cm - 1e-9 && r.reach && r.margin >= req_for(q) - 1e-9;
    if (ok0) {
      break;
    }
    b_guess = r.b;
    ++work_;
    const InstantResult r2 = m_.evaluate(q, b_guess);
    if (r2.hi - r2.lo < r.hi - r.lo - 1e-9) {
      break;
    }
    r = r2;
  }
  const double width = r.hi - r.lo;
  // A set the gait never lifts together does not stand, whatever its margin.
  const bool allowed = !is_forbidden_set(in_.model, q.airborne, m_.is_climb());
  bool ok =
      allowed && width >= t_.min_corridor_cm - 1e-9 && r.reach && r.margin >= req_for(q) - 1e-9;
  if (allowed && !ok && width >= t_.min_corridor_cm - 1e-9 &&
      (!r.reach || r.margin > req_for(q) - kHopelessMarginCm)) {
    // Somewhere else in the corridor, perhaps: the margin moves with the
    // corners' fore/aft and the centre of mass's height.
    const double hi = min(r.hi, r.lo + 60.0);
    for (int p = 0; p <= kMarginProbes && !ok; ++p) {
      InstantResult rp = r;
      m_.pose_at(q, r.lo + 0.25 + (hi - r.lo - 0.5) * p / kMarginProbes, rp);
      if (rp.reach && (!r.reach || rp.margin > r.margin)) {
        r = rp;
        ok = r.margin >= req_for(q) - 1e-9;
      }
    }
  }
  if (ok) {
    // The margin must hold over min_corridor_cm of chassis heights, as the chassis height's path
    // asks (height_path), not at one height only: about the pose found, else about another in the
    // corridor.
    const double half = 0.5 * t_.min_corridor_cm;
    auto holds_at = [&](double b) {
      InstantResult x = r;
      m_.pose_at(q, b, x);
      return x.reach && x.margin >= req_for(q) - 1e-9;
    };
    if (!(holds_at(r.b - half) && holds_at(r.b + half))) {
      ok = false;
      const double lo = r.lo + half, hi = min(r.hi, r.lo + 60.0) - half;
      for (int p = 0; p <= kMarginProbes && !ok && hi >= lo; ++p) {
        const double c = lo + (hi - lo) * p / kMarginProbes;
        if (holds_at(c - half) && holds_at(c) && holds_at(c + half)) {
          m_.pose_at(q, c, r);
          ok = true;
        }
      }
    }
  }
  if (out) {
    *out = r;
  }
  return ok;
}

void Planner::speed_envelope(Plan &p) const {
  const double started = clock_seconds();
  const int k0 = index(level_from_s_);
  // From scratch for these paths: a cap another path needed may not be
  // needed now.
  for (int k = 0; k < num_s_; ++k) {
    p.v_cap[k] = free_cap(k);
    p.cap_by[k] = kNone;
  }
  apply_level_in_cap(p);
  // What the planned tilt's easings need.
  for (int k = 0; k < num_s_ && count(p.tilt_cap) == num_s_; ++k) {
    if (p.v_cap[k] > p.tilt_cap[k]) {
      p.v_cap[k] = p.tilt_cap[k];
      p.cap_by[k] = kCapTilt;
    }
  }
  // What the seat's shift needs (plan_seat).
  for (int k = 0; k < num_s_ && count(p.seat_cap) == num_s_; ++k) {
    if (p.v_cap[k] > p.seat_cap[k]) {
      p.v_cap[k] = p.seat_cap[k];
      p.cap_by[k] = kCapSeat;
    }
  }
  // A centre wheel walks within center_shift_speed: no faster travel than
  // lets it cover its walk (a planned stop's re-pose is made at rest).
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  for (int side = 0; side < 2; ++side) {
    for (int k = 1; centre_[side] != kNone && k < num_s_; ++k) {
      const double dx = abs(p.x[side][k] - p.x[side][k - 1]);
      if (dx > 1e-9 && !is_dwell(p, k)) {
        for (const int j : {k - 1, k}) {
          if (p.v_cap[j] > ds_ * css / dx) {
            p.v_cap[j] = ds_ * css / dx;
            p.cap_by[j] = kCapWalk;
          }
        }
      }
    }
  }
  // The drive under the planned seat's forward shifts (plan_seat): every lead and tail about them
  // is timed at the speed the base will run. The caps without it are kept beside (each cap below
  // goes on both), for the speed without it.
  std::vector<double> cap_no_fore;
  for (int k = 0; k < num_s_ && count(p.fore_cap) == num_s_; ++k) {
    if (p.v_cap[k] > p.fore_cap[k]) {
      if (count(cap_no_fore) == 0) {
        cap_no_fore = p.v_cap;
      }
      p.v_cap[k] = p.fore_cap[k];
      p.cap_by[k] = kCapFore;
    }
  }
  const bool fore = count(cap_no_fore) == num_s_;
  // The legs' geometry with these paths; which corners stay up from the
  // start depends on the timing, and what stands standing still on that.
  compute_geometry(p);
  passes(p);
  compute_timing(p);
  compute_static(p);
  // What each sample was last found with (its sets off the ground and on the far side): within this
  // call the paths do not change, so a sample whose sets did not either needs no second look.
  std::vector<std::uint64_t> checked;
  std::vector<std::uint8_t> checked_ok;
  checked.assign(num_s_, std::numeric_limits<std::uint64_t>::max());
  checked_ok.assign(num_s_, 0);
  std::uint32_t held_mask = held_from_start_mask(p);
  // The speed (cm/s) at which a wheel's lift lead (or landing tail) just reaches sample S, the
  // speed taken as constant over the lead (tail). (Not padded for compute_air_masks' half sample:
  // capped 3% under it and timed again, a lead that still reaches S is capped again only where the
  // set there still fails -- a padded cap slowed plans that stood.)
  auto lead_speed = [&](const WheelPlan &w, double s) {
    return max(0.0, w.s_clear - s) / max(1e-3, w.t_lift);
  };
  // (A centre wheel landing while its side's rear corner is up, with
  // Curb.RearLiftAtCentreTouchdown: down by S is enough, its load to come.)
  auto tail_speed = [&](const WheelPlan &w, double s, int k) {
    const bool touch = touch_lift() && m_.is_centre(w.leg) && has(p.air, k) &&
                       (p.air[k] & rear_mask_[m_.side(w.leg)]) != 0;
    return max(0.0, s - w.s_land) / max(1e-3, w.t_plant + (touch ? 0.0 : kLoadSeconds));
  };
  for (int round = 0; round < kMaxSpeedRounds; ++round) {
    passes(p);
    compute_timing(p);
    bool new_ = false;
    // Caps the stretch [A, B] at Cap and times the plan again at once (the samples ahead see this
    // cap's leads and tails, so one pass settles a stretch). A cap under the floor tries the floor
    // first: where sample K stands with it, the floor it is. True when it stays under.
    auto cap_stretch = [&](int a, int b, double cap, int k, int by) {
      // The cap is worked out as if the speed were constant over the lead or tail (and the leg's
      // times did not change with it): where the stretch is already that slow and the sample still
      // fails, a little slower.
      double most = 0.0;
      for (int j = max(0, a); j <= min(num_s_ - 1, b); ++j) {
        most = max(most, p.v_cap[j]);
      }
      if (cap >= most - 1e-6) {
        cap = 0.97 * most;
      }
      auto apply = [&](double c) {
        for (int j = max(0, a); j <= min(num_s_ - 1, b); ++j) {
          if (p.v_cap[j] > c + 1e-6) {
            p.v_cap[j] = c;
            p.cap_by[j] = by;
            new_ = true;
          }
          if (fore) {
            cap_no_fore[j] = min(cap_no_fore[j], c);
          }
        }
        passes(p);
        compute_timing(p);
      };
      if (cap >= floor_ - 1e-6) {
        apply(cap);
        return false;
      }
      apply(min(cruise_, floor_));
      if (stands(p, query(p, k, p.air[k], p.far_side[k]), b_guess_at(p, k))) {
        return false;
      }
      apply(cap);
      return true;
    };
    // A drive-stance corner held up from the start or not, as this round's timing has it (a slower
    // plan lifts it later): what stands standing still taken again where that changed.
    if (held_from_start_mask(p) != held_mask) {
      held_mask = held_from_start_mask(p);
      compute_static(p);
      checked.assign(num_s_, std::numeric_limits<std::uint64_t>::max());
    }
    for (int k = 0; k < num_s_; ++k) {
      p.fail[k] = p.static_ok[k] || k < k0 ? Fail::NONE : Fail::STATIC;
    }
    // No lift begins before the level-in is done: slow enough that its
    // lead fits after it.
    for (int i = 0; i < n_; ++i) {
      const WheelPlan &w = p.wheels[i];
      if (!w.held_from_start && w.s_lift_start < level_from_s_ - 1e-6 &&
          w.s_clear > level_from_s_) {
        const double cap = 0.97 * (w.s_clear - level_from_s_) / max(1e-3, w.t_lift);
        for (int j = index(level_from_s_); j <= index(w.s_clear); ++j) {
          if (p.v_cap[j] > cap + 1e-6) {
            p.v_cap[j] = cap;
            p.cap_by[j] = kCapAfterLevelIn + i;
            new_ = true;
          }
          if (fore) {
            cap_no_fore[j] = min(cap_no_fore[j], cap);
          }
        }
      }
    }
    for (int k = k0; k < num_s_; ++k) {
      if (!p.static_ok[k] || p.air[k] == p.static_air[k]) {
        continue;
      }
      // (Its touching and carrying sets too: the query takes them, and a
      // re-timing moves a landing's touchdown under sets that stay.)
      const std::uint32_t touch = (has(p.touch, k) ? p.touch[k] : 0u) & p.air[k];
      const std::uint32_t carry = (has(p.carry, k) ? p.carry[k] : 0u) & p.air[k];
      const std::uint64_t key = (static_cast<std::uint64_t>(carry) << 48) |
                                (static_cast<std::uint64_t>(p.air[k]) << 32) |
                                (static_cast<std::uint64_t>(touch) << 16) | p.far_side[k];
      if (checked[k] != key) {
        checked[k] = key;
        checked_ok[k] = stands(p, query(p, k, p.air[k], p.far_side[k]), b_guess_at(p, k)) ? 1 : 0;
      }
      if (checked_ok[k]) {
        continue;
      }
      const double s = s_at(k);
      // Up here only for the speed: a wheel lifting ahead of its window (its lead) or landing after
      // it (its tail). Slowing to v_w over its lead or tail takes it off the ground here. Of those
      // whose absence lets the robot stand, the one that slows least -- a local gap cap (a gap
      // cap): where the centre wheels stand so that a pair may be up together, they may overlap
      // there.
      double best = -1.0;
      int best_w = kNone;
      bool best_lead = false;
      for (int i = 0; i < n_; ++i) {
        if (!((p.air[k] >> i) & 1u) || ((p.static_air[k] >> i) & 1u)) {
          continue;
        }
        const WheelPlan &w = p.wheels[i];
        const bool lead = s < w.s_clear;
        const double v = lead ? lead_speed(w, s) : tail_speed(w, s, k);
        if (v <= best) {
          continue;
        }
        // Pointless where the wheel's own window has no pose standing
        // still: that fails there whatever the speed.
        bool static_bad = false;
        for (int j = p.geom[i].k_up; j < p.geom[i].k_down && !static_bad; ++j) {
          static_bad = !p.static_ok[j];
        }
        if (static_bad) {
          continue;
        }
        const std::uint32_t set = p.air[k] & ~(1u << i);
        const std::uint32_t set_far = p.far_side[k] | (lead ? 0u : (1u << i));
        if (stands(p, query(p, k, set, set_far), b_guess_at(p, k))) {
          best = v;
          best_w = i;
          best_lead = lead;
        }
      }
      if (best_w != kNone) {
        const WheelPlan &wp = p.wheels[best_w];
        if (cap_stretch(best_lead ? k : index(wp.s_land), best_lead ? index(wp.s_clear) : k,
                        0.97 * best, k, best_w)) {
          p.fail[k] = Fail::SLOW;
        }
        continue;
      }
      // Otherwise: the wheels up here only for the speed, added slowest first until the set fails;
      // that one's speed is the cap, over the stretch its lead or tail runs.
      struct Induced {
        int leg;
        double v;
        bool lead;
      };
      SmallVector<Induced, kMaxPlanLegs> induced;
      for (int i = 0; i < n_; ++i) {
        if (!((p.air[k] >> i) & 1u) || ((p.static_air[k] >> i) & 1u)) {
          continue;
        }
        const WheelPlan &w = p.wheels[i];
        induced.push_back(s < w.s_clear ? Induced{i, lead_speed(w, s), true}
                                        : Induced{i, tail_speed(w, s, k), false});
      }
      sort(induced, [](const Induced &a, const Induced &b) { return a.v < b.v; });
      std::uint32_t set = p.static_air[k], set_far = p.static_far[k];
      for (const Induced &w : induced) {
        set |= 1u << w.leg;
        set_far &= ~(1u << w.leg);
        if (stands(p, query(p, k, set, set_far), b_guess_at(p, k))) {
          continue;
        }
        // Pointless where the wheel's own window has no pose standing
        // still: that fails there whatever the speed.
        const LegGeom &g = p.geom[w.leg];
        bool static_bad = false;
        for (int j = g.k_up; j < g.k_down && !static_bad; ++j) {
          static_bad = !p.static_ok[j];
        }
        if (static_bad) {
          break;
        }
        const WheelPlan &wp = p.wheels[w.leg];
        if (cap_stretch(w.lead ? k : index(wp.s_land), w.lead ? index(wp.s_clear) : k,
                        max(0.0, 0.97 * w.v), k, w.leg)) {
          p.fail[k] = Fail::SLOW;
        }
        break;
      }
    }
    if (!new_) {
      break;
    }
  }
  passes(p);
  compute_timing(p);
  // What the caps left: a sample whose sets at the planned speed still do
  // not stand fails for the speed (the caps could not part them).
  for (int k = k0; k < num_s_; ++k) {
    if (p.fail[k] == Fail::NONE && p.static_ok[k] && p.air[k] != p.static_air[k] &&
        !stands(p, query(p, k, p.air[k], p.far_side[k]), b_guess_at(p, k))) {
      p.fail[k] = Fail::SLOW;
    }
  }
  // The speed without the drive's slowing under the seat: the seat's shift
  // makes that up for the rider.
  p.v_no_fore.clear();
  if (fore) {
    std::vector<double> v = p.v;
    std::swap(p.v_cap, cap_no_fore);
    passes(p);
    std::swap(p.v_no_fore, p.v);
    std::swap(p.v_cap, cap_no_fore);
    p.v = std::move(v);
  }
  // The least speed once risen from rest -- from where the speed first stops rising -- planned
  // stops apart (the drive's slowing under the seat apart).
  const std::vector<double> &v_ref = fore ? p.v_no_fore : p.v;
  p.v_floor = cruise_;
  const int k_rise = rise_end(p);
  const std::vector<std::uint8_t> at_stop = stop_runs(p);
  for (int k = k_rise; k < num_s_; ++k) {
    if (!at_stop[k]) {
      p.v_floor = min(p.v_floor, v_ref[k]);
    }
    // Under the floor fails unless a slow crossing is allowed; stopped
    // (kStopSpeedCmS) fails anywhere but at a planned stop.
    if (k >= k0 && p.fail[k] == Fail::NONE && !at_stop[k] &&
        (p.v[k] <= kStopSpeedCmS + 1e-6 || (p.v[k] < floor_ - 1e-6 && !t_.allow_slow_crossing))) {
      p.fail[k] = Fail::SLOW;
    }
  }
  time_speed_ += clock_seconds() - started;
}

bool Planner::centre_paths_knots(Plan &p, double xf, double x_lift, double x_land, double xr,
                                 bool smoothed, bool per_side, bool drop_walk,
                                 bool from_start) const {
  // (Held or not as these paths are: a round before may have held them.)
  p.ground_held = false;
  // Each centre wheel stands at least XF (cm past where it began) forward while either front corner
  // is off the ground, at least -XR aft while either rear one is; it heads for XLift as it comes to
  // lift and for XLand as it lands; elsewhere it stays where it is, as late as it can, and goes
  // home at the end -- within center_shift_speed, a planted wheel never walking aft faster than
  // kMaxAftWalkPerCm of the travel. It may walk from the start. "Both front corners up" is where
  // their stretches off the ground overlap (at an angle, one lifts as the other lands), at no less
  // than the floor speed: a cap that parts them is not to be planned around, the overlap the plan
  // means to keep is.
  Plan at_floor = p;
  for (int k = 0; k < num_s_; ++k) {
    at_floor.v_cap[k] = max(at_floor.v_cap[k], min(cruise_, floor_));
  }
  passes(at_floor);
  compute_timing(at_floor);
  // And, for a smooth walk's holds, at the cruise speed: a centre wheel's lift and landing fall
  // somewhere between the two, wherever the plan's speed puts them.
  const bool holds = smoothed && walk_hold_cm() > 0.0;
  Plan at_cruise;
  if (holds) {
    at_cruise = p;
    for (int k = 0; k < num_s_; ++k) {
      at_cruise.v_cap[k] = cruise_;
    }
    passes(at_cruise);
    compute_timing(at_cruise);
  }
  // The stretches a front corner and a rear corner are off the ground (travel, cm): over both
  // corners of an axle, where their stretches overlap (front_b < front_a: none); or, per side, that
  // side's corner's own, so that at an angle each centre wheel walks forward as its own front goes
  // over and aft as its own rear does. (drop_walk: a front's ends as it begins to set down.)
  auto windows = [&](int on_side, double &front_a, double &front_b, double &rear_a, double &rear_b,
                     double &rear_c) {
    front_a = rear_a = rear_c = -std::numeric_limits<double>::max();
    front_b = rear_b = std::numeric_limits<double>::max();
    int num_front = 0, num_rear = 0;
    for (int i = 0; i < n_; ++i) {
      if (m_.is_centre(i) || (on_side >= 0 && m_.side(i) != on_side)) {
        continue;
      }
      const WheelPlan &w = at_floor.wheels[i];
      if (m_.axle(i) == Axle::FRONT) {
        front_a = max(front_a, w.s_lift_start);
        front_b = min(front_b, drop_walk ? w.s_land : w.s_loaded);
        ++num_front;
      } else if (m_.axle(i) == Axle::REAR) {
        rear_a = max(rear_a, w.s_lift_start);
        rear_b = min(rear_b, w.s_loaded);
        rear_c = max(rear_c, w.s_clear);
        ++num_rear;
      }
    }
    if (num_front == 0 || front_b < front_a) {
      front_b = -1.0;
    }
    if (num_rear == 0 || rear_b < rear_a) {
      rear_b = -1.0;
    }
  };
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  for (int side = 0; side < 2; ++side) {
    const int leg = centre_[side];
    if (leg == kNone) {
      continue;
    }
    double front_a, front_b, rear_a, rear_b, rear_c;
    windows(per_side ? side : -1, front_a, front_b, rear_a, rear_b, rear_c);
    // With Curb.ChoreographyRearDuringLift the aft stand is due once the rear corners are clear
    // rather than as they leave the ground: the walk from the landing overlaps their lift.
    const double rear_from =
        rear_during_lift_on() && rear_c > rear_a ? min(rear_c, rear_b) : rear_a;
    const double x0 = centre_x0(side);
    // (from_start: the knots are this wheel's own offsets from where it
    // began.)
    const double off = from_start ? x0 : 0.0;
    const double kf = xf + off, k_lift = x_lift + off, k_land = x_land + off, kr = xr + off;
    const WheelPlan &w = at_floor.wheels[leg];
    const WheelPlan &wc = holds ? at_cruise.wheels[leg] : w;
    const Vec2d reach = centre_reach_x(side);
    const double low = reach.x(), high = reach.y();
    int stuck = kNone;
    bool path_found = false;
    // Smooth: still on the chassis as it leaves the ground and as it lands, its walks eased in and
    // out. Else the walk as fast and as late as its knots allow (as before v3); the planner tries
    // both.
    {
      std::vector<Vec2d> bands;
      std::vector<double> up, down, wish;
      std::vector<std::uint8_t> wanted;
      bands.assign(num_s_, Vec2d(reach.x() - 0.01, reach.y() + 0.01));
      up.assign(num_s_, 0.0);
      down.assign(num_s_, 0.0);
      wish.assign(num_s_, x0);
      wanted.assign(num_s_, 0);
      auto bound = [&](double a, double b, double lo, double hi) {
        for (int k = max(0, index(a)); k <= index(b) && k < num_s_; ++k) {
          bands[k] = Vec2d(max(bands[k].x(), lo), min(bands[k].y(), hi));
        }
      };
      auto want = [&](double a, double b, double x) {
        for (int k = max(0, index(a)); k <= index(b) && k < num_s_; ++k) {
          wish[k] = x;
          wanted[k] = 1;
        }
      };
      // The smooth path is averaged over +-Smooth at the end (smooth_centre_path), so every bound
      // and hold is set that much wider: the average over a window wholly inside one keeps to it.
      const double smooth = smoothed ? walk_smooth_cm() : 0.0;
      const double hold = smoothed ? walk_hold_cm() : 0.0;
      // Still on the chassis while it leaves the ground and while it lands and takes load -- a
      // wheel that touches down walking meets the ground at another speed than its tread's -- over
      // where its lift and landing fall at any speed from the floor to the cruise.
      const WheelPlan &wf = walk_hold_whole_span() ? w : wc;
      const Vec2d lift_hold(min(wf.s_lift_start, wc.s_lift_start) - hold - smooth,
                            max(wf.s_lift_start, wc.s_lift_start) + hold + smooth);
      const Vec2d land_hold(min(wf.s_down, wc.s_down) - hold - smooth,
                            max(wf.s_loaded, wc.s_loaded) + hold + smooth);
      auto held = [&](int k) {
        const double s = s_at(k);
        return hold > 0.0 && ((s >= lift_hold.x() && s <= lift_hold.y()) ||
                              (s >= land_hold.x() && s <= land_hold.y()));
      };
      // Its own crossing: towards XLift from the end of the front corners' to its lift, towards
      // XLand from there to its landing (or, unsmoothed, to its window and its load). (Wanted only
      // around the lift and the landing, so that with Curb.WalkEarly the walks to them are ramps;
      // without it the tube still brings the wheel there as late as it can.)
      const bool early = walk_early_on();
      if (hold > 0.0) {
        want(early ? lift_hold.x() : (front_b >= 0.0 ? front_b : 0.0), lift_hold.y(), k_lift);
        want(early ? land_hold.x() : lift_hold.y(), land_hold.y(), k_land);
      } else {
        want(early ? w.s_lift_start - kEventPadCm : (front_b >= 0.0 ? front_b : 0.0), w.s_clear,
             k_lift);
        want(early ? w.s_down - kEventPadCm : w.s_clear, w.s_loaded + kEventPadCm, k_land);
      }
      if (front_b >= 0.0) {
        want(front_a - kEventPadCm - smooth, front_b + kEventPadCm + smooth, kf);
        bound(max(front_a - kEventPadCm, level_from_s_) - smooth, front_b + kEventPadCm + smooth,
              kf - 0.01, high + 0.01);
      }
      if (rear_b >= 0.0) {
        want(rear_from - kEventPadCm - smooth, rear_b + kEventPadCm + smooth, kr);
        bound(max(rear_from - kEventPadCm, level_from_s_) - smooth, rear_b + kEventPadCm + smooth,
              low - 0.01, kr + 0.01);
      }
      bound(s_at(num_s_ - 1) - smooth, s_at(num_s_ - 1), x0 - 0.01, x0 + 0.01);
      // Between two wanted positions (and from the level-in to the first, and from the last home):
      // a ramp over the whole stretch, so the wheel walks gently as the robot drives rather than as
      // late as it can at center_shift_speed. The tube still bounds it.
      if (walk_early_on()) {
        const int kl = max(0, index(level_from_s_));
        for (int k = kl; k < num_s_;) {
          if (wanted[k]) {
            ++k;
            continue;
          }
          const int a = k;
          while (k < num_s_ && !wanted[k]) {
            ++k;
          }
          const int b = k;
          const double from = a > kl ? wish[a - 1] : x0;
          const double to = b < num_s_ ? wish[b] : x0;
          // The walk home at the end over kWalkHomeCm at most: Settle waits
          // for the centre wheels to be home.
          const int over =
              b < num_s_ ? b - a + 1 : min(b - a + 1, max(1, round_to_int(kWalkHomeCm / ds_)));
          for (int j = a; j < b; ++j) {
            wish[j] = from + (to - from) * min(1.0, static_cast<double>(j - a + 1) /
                                                        static_cast<double>(over));
          }
        }
      }
      // At the cruise speed first: a walk that keeps to it keeps to any slower one, and never asks
      // the robot to slow for it. Where that does not fit, at the floor speed: the speed envelope
      // then slows the robot where it walks (its walk cap).
      for (const double v : {cruise_, max(floor_, kMinTimingSpeed)}) {
        const double step = ds_ * css / v;
        for (int k = 1; k < num_s_; ++k) {
          // Fast aft only inside its own window, where it is off the
          // ground at any speed.
          const bool air =
              in_window(leg, p, k, p.x[side][k]) && in_window(leg, p, k - 1, p.x[side][k - 1]);
          up[k] = step;
          down[k] = air ? step : min(step, aft_walk_per_cm() * ds_);
          if (is_dwell(p, k)) {
            // At rest at a planned stop: any re-pose.
            up[k] = down[k] = 1e6;
          } else if (held(k)) {
            up[k] = down[k] = 0.0;
          }
        }
        std::vector<double> path;
        if (rate_path(bands, up, down, x0, wish, path, stuck)) {
          p.x[side] = smooth_centre_path(path, smooth, ds_);
          path_found = true;
          ground_hold_path(p, at_floor, side, bands, up, down, wish, smooth, hold);
          break;
        }
      }
    }
    if (!path_found) {
      p.fail_why = text("the %s centre wheel cannot walk between its knots in time (at %.0f cm)",
                        side ? "+Y" : "-Y", s_at(max(0, stuck)));
      return false;
    }
  }
  return true;
}

int Planner::ground_hold_start_k(const Plan &timed, int side, double smooth, double hold) const {
  const int leg = centre_[side];
  const WheelPlan &w = timed.wheels[leg];
  const int from = hold_from();
  int k = num_s_ - 1;
  if (from >= 2 && count(timed.x[side]) == num_s_) {
    // As it is set down: from the first sample past the end of its window by the pad (its landing
    // begun there, its distance past the edge kept from then on, the timing taken from the window's
    // end as before) -- a wheel walked aft at the travel's rate any earlier would never come past
    // its window. (Or, where its own walk sets it down nearer the edge than that -- walked aft over
    // the ground as it lands -- from where that walk has it touch down.)
    const double pad = max(0.0, static_cast<double>(setting_centre_ground_hold_land_pad.get()));
    const int kt = index(w.s_down);
    const double need = min(d_down_[leg] + pad, m_.distance_past(leg, s_at(kt), timed.x[side][kt]));
    k = timed.geom[leg].k_down;
    while (k < num_s_ - 1 && m_.distance_past(leg, s_at(k), timed.x[side][k]) < need - 1e-6) {
      ++k;
    }
    // (Its first step aft is the one into the sample after: it stands
    // still from that first sample past the pad.)
    k = min(num_s_ - 1, k + 1 + ceil_to_int(smooth / ds_));
  } else {
    k = index((from == 1 ? w.s_down : w.s_loaded) + kEventPadCm + hold + smooth);
  }
  return max(k, max(1, index(level_from_s_)));
}

void Planner::ground_hold_path(Plan &p, const Plan &at_floor, int side,
                               std::span<const Vec2d> bands, std::span<const double> up,
                               std::span<const double> down, std::span<const double> wish,
                               double smooth, double hold) const {
  // From where its stand begins (ground_hold_start_k) until the last rear corner has landed, the
  // wheel stands still on the ground as the chassis moves on over it -- walking aft at the travel's
  // own rate (a planted wheel walks no faster) as far as its 5-bar reaches with the chassis a
  // corridor -- so that the support on the level the robot goes to (the curb's top, or the road at
  // its foot) grows with the travel while the rear corners are up, and the seat carries less of the
  // balance. Never less far aft than the walk it replaces; home after.
  const double ground_hold = centre_ground_hold_cm();
  const int leg = centre_[side];
  if (ground_hold <= 0.0 || ground_hold_off_ || !hand_off() || leg == kNone ||
      count(wish) != num_s_) {
    return;
  }
  // Timed with the walk just planned: where its stand begins (a stretch timed with the last round's
  // walk could begin it short of its window's end, where walking aft at the travel's rate it would
  // never come down).
  Plan timed = at_floor;
  timed.x[0] = p.x[0];
  timed.x[1] = p.x[1];
  compute_geometry(timed);
  compute_timing(timed);
  // (And what is up standing still with these walks, for the hold's
  // standing check.)
  compute_static_masks(timed);
  const double loaded = timed.wheels[leg].s_loaded;
  const int k_down_was = timed.geom[leg].k_down;
  double last_rear = -std::numeric_limits<double>::max();
  for (int i = 0; i < n_; ++i) {
    if (m_.axle(i) == Axle::REAR) {
      last_rear = max(last_rear, timed.wheels[i].s_loaded);
    }
  }
  const int ka = ground_hold_start_k(timed, side, smooth, hold);
  const int kb = min(index(last_rear), num_s_ - 1);
  // (Why a hold was not planned, with Curb.PlanDebug 3.)
  auto why = [&](const std::string &reason) {
    if (plan_debug_offers()) {
      tried_.push_back(text("dbghold side %d: no hold from %.0f to %.0f cm: %s", side, s_at(ka),
                            s_at(kb), reason));
    }
  };
  if (kb <= ka) {
    why("the last rear lands before it would stand");
    return;
  }
  const double x0 = centre_x0(side);
  const double deepest =
      max(max(centre_reach_x(side).x(), x0 - ground_hold), ground_hold_aft_most_x_[side]);
  std::vector<double> wish2(wish.begin(), wish.end());
  std::vector<double> down2(down.begin(), down.end());
  bool deeper = false;
  // No further aft than keeps the robot standing with the seat at home --
  // the aft end of its reach, where with the hand-off it waits
  // -- and as much over the margin as the seat would be sent for
  // (Curb.SeatEnoughCm and the climb's seat reserve): a wheel walked deeper
  // buys the seat nothing and walks the further home at the end, where
  // the front corners' lift into the drive stance waits for it.
  const ModelSeat &seat = in_.model.seat;
  const double seat_spare = max(0.0, static_cast<double>(setting_seat_enough.get())) +
                            max(0.0, static_cast<double>(setting_climb_seat_reserve.get()));
  auto enough = [&](int k, double from, double deep) {
    if (!seat.shifts() || deep >= from - 1e-6) {
      return deep;
    }
    const std::uint32_t bit = 1u << leg;
    const double need = req_for(timed.air[k] & ~bit) + seat_spare;
    auto margin_at = [&](double x) {
      InstantQuery q = query(timed, k, timed.air[k] & ~bit, timed.far_side[k] | bit);
      q.x[leg] = x;
      q.seat_x = seat.x_range.x();
      ++work_;
      return m_.evaluate(q, b_guess_at(timed, k)).margin;
    };
    const double mf = margin_at(from);
    if (mf >= need) {
      return from;
    }
    const double md = margin_at(deep);
    if (md <= mf + 1e-6) {
      // Deeper buys the seat nothing here.
      return from;
    }
    if (md <= need) {
      return deep;
    }
    // The margin all but linear in the wheel's fore/aft (the support's
    // edge it stands on): there, and a centimetre deeper to be sure.
    return max(deep, from + (deep - from) * (need - mf) / (md - mf) - 1.0);
  };
  // Each sample's deepest and enough; then the enough brought earlier at the walk's own rate -- a
  // wheel walking aft no faster than the travel must begin in time to stand where a later sample
  // needs it.
  std::vector<double> deep_at, need_at;
  deep_at.assign(kb - ka + 1, kNoValue);
  need_at.assign(kb - ka + 1, kNoValue);
  double prev = kNoValue;
  // Walking aft at the travel's own rate -- as fast as center_shift_speed lets it at the speed
  // timed here (the walk it replaces was stepped at the cruise speed, and held still about its
  // landing): a wheel standing still on the ground, or as near as the walk's speed allows.
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  for (int k = ka; k <= kb; ++k) {
    if (!is_dwell(timed, k)) {
      const double v = max(kMinTimingSpeed, max(timed.v[k], timed.v[k - 1]));
      down2[k] = min(aft_walk_per_cm() * ds_, ds_ * css / v);
    }
    const double from = max(x0, p.x[side][k]);
    const double deep = deepest_standing_x(timed, side, k, from, deepest);
    if (deep < kNoValue) {
      // Every other sample weighed (between, the last one weighed).
      const double here = ((k - ka) % 2 == 0 || prev >= kNoValue) ? enough(k, from, deep) : prev;
      prev = here;
      deep_at[k - ka] = deep;
      need_at[k - ka] = max(deep, here);
    }
  }
  // Each sample's need a servo lag sooner (and a sample): the wheel follows its command that far
  // behind, so a walk planned to arrive as a rear corner lifts arrived that much short of it (the
  // lift then blocked, the robot braked for it).
  {
    const double tau = max(0.0, static_cast<double>(t_.servo_lag_seconds));
    const std::vector<double> need0 = need_at;
    for (int k = ka; k <= kb; ++k) {
      const int l = ceil_to_int(max(kMinTimingSpeed, timed.v[k]) * tau / ds_) + 1;
      for (int j = k + 1; j <= min(kb, k + l); ++j) {
        if (need0[j - ka] < kNoValue) {
          need_at[k - ka] =
              need_at[k - ka] < kNoValue ? min(need_at[k - ka], need0[j - ka]) : need0[j - ka];
        }
      }
    }
  }
  for (int k = kb - 1; k >= ka; --k) {
    if (need_at[k + 1 - ka] < kNoValue) {
      const double ahead = need_at[k + 1 - ka] + down2[k + 1];
      need_at[k - ka] = need_at[k - ka] < kNoValue ? min(need_at[k - ka], ahead) : ahead;
    }
  }
  for (int k = ka; k <= kb; ++k) {
    const double want = need_at[k - ka] < kNoValue && deep_at[k - ka] < kNoValue
                            ? max(deep_at[k - ka], need_at[k - ka])
                            : kNoValue;
    if (want < min(wish2[k], p.x[side][k]) - 1e-6) {
      wish2[k] = want;
      deeper = true;
    } else {
      wish2[k] = min(wish2[k], p.x[side][k]);
    }
  }
  // Standing until the last rear corner has landed -- never walking forward again while one is
  // still to come down, though the seat at home no longer needs it as deep: the support it gives
  // there is what the rear's landing comes down onto (walked home early, with a rear still up on an
  // oblique descent, the robot rolled onto that rear). Its own side's rear: the support's edge it
  // stands at runs to that corner.
  if (deeper && setting_centre_ground_hold_until_rear.get() != 0) {
    double side_rear = -std::numeric_limits<double>::max();
    for (int i = 0; i < n_; ++i) {
      if ((rear_mask_[side] >> i) & 1u) {
        side_rear = max(side_rear, timed.wheels[i].s_loaded);
      }
    }
    const int ks = side_rear > -std::numeric_limits<double>::max() ? min(index(side_rear), kb) : kb;
    // (No deeper at any sample than it stands there: its own deepest,
    // where the corridor narrows while the rear is up.)
    double run = wish2[ka];
    for (int k = ka + 1; k <= ks; ++k) {
      run = min(run, wish2[k]);
      const double standing = deep_at[k - ka] < kNoValue ? deep_at[k - ka] : wish2[k];
      wish2[k] = min(wish2[k], max(run, standing));
    }
  }
  std::vector<double> path;
  int stuck = kNone;
  if (!deeper || !rate_path(bands, up, down2, x0, wish2, path, stuck)) {
    if (plan_debug_offers()) {
      why(deeper ? text("no path (stuck at %.0f cm)", s_at(max(0, stuck)))
                 : "no deeper than its walk anywhere");
    }
    return;
  }
  std::vector<double> held = smooth_centre_path(path, smooth, ds_);
  // Its landing where it was: the walk aft only once it is past its window (and, held as it is set
  // down, touching down no nearer the edge than the pad).
  timed.x[side] = held;
  compute_geometry(timed);
  compute_timing(timed);
  if (abs(timed.wheels[leg].s_loaded - loaded) > ds_ + 1e-6 ||
      timed.geom[leg].k_down != k_down_was) {
    if (plan_debug_offers()) {
      why(text("its landing moved (loaded %.1f -> %.1f, window's end %d -> %d)", loaded,
               timed.wheels[leg].s_loaded, k_down_was, timed.geom[leg].k_down));
    }
    return;
  }
  if (hold_from() >= 2) {
    // (No nearer the edge than the pad, or than the walk it refines sets
    // it down.)
    const double pad = max(0.0, static_cast<double>(setting_centre_ground_hold_land_pad.get()));
    const int kt = index(timed.wheels[leg].s_down);
    if (m_.distance_past(leg, s_at(kt), held[kt]) <
        min(d_down_[leg] + pad, m_.distance_past(leg, s_at(kt), p.x[side][kt])) - 0.5) {
      if (plan_debug_offers()) {
        std::string ds;
        for (int k = k_down_was; k <= min(kt, k_down_was + 14); ++k) {
          ds += text(" %d:%.1f/%.1f", k, m_.distance_past(leg, s_at(k), held[k]),
                     m_.distance_past(leg, s_at(k), p.x[side][k]));
        }
        why(text("it would touch down %.1f cm past the edge (window's end %.1f; from %d, smooth "
                 "%.1f, held/was:%s)",
                 m_.distance_past(leg, s_at(kt), held[kt]), d_down_[leg], ka, smooth, ds));
      }
      return;
    }
  }
  p.x[side] = std::move(held);
  p.ground_held = true;
}

void Planner::centre_status(const Plan &p, int leg, int k, double x, double v, bool &air,
                            bool &far_side) const {
  // From its own distance past the edge: off the ground from its lift
  // lead before the window to its landing tail after it.
  const WheelPlan &w = p.wheels[leg];
  const double d = m_.distance_past(leg, s_at(k), x);
  const double share = m_.normal_share();
  const double lead_d = v * w.t_lift * share;
  const double tail_d = v * (w.t_plant + kLoadSeconds) * share;
  air = d >= d_up_[leg] - lead_d && d < d_down_[leg] + tail_d;
  far_side = d >= d_down_[leg] + tail_d;
}

std::vector<int> Planner::dp_stages(const Plan &q, int ka, int kb) const {
  // Every kDpStageCm, and either side of every planned stop's dwell (where
  // a re-pose is made at rest), from KA to KB.
  const int stage_every = max(1, round_to_int(kDpStageCm / ds_));
  std::vector<int> stages;
  for (int k = ka; k <= kb; k += stage_every) {
    stages.push_back(k);
  }
  add_unique(stages, kb);
  for (int k = ka; k < kb; ++k) {
    if (has(q.stop, k) && q.stop[k]) {
      add_unique(stages, k);
      add_unique(stages, k + 1);
    }
  }
  sort(stages);
  return stages;
}

double Planner::dp_score(const InstantQuery &q, double b_guess) const {
  // What an instant keeps: its margin over the requirement and its corridor over the least,
  // whichever is less; a pose that does not reach, or a set never lifted together, is no pose.
  ++work_;
  const InstantResult r = m_.evaluate(q, b_guess);
  ++count_feasible_;
  return r.lo > r.hi || !r.reach || is_forbidden_set(in_.model, q.airborne, m_.is_climb())
             ? -1e6
             : min(r.margin - req_for(q), r.width() - t_.min_corridor_cm);
}

void Planner::centre_paths_dp(Plan &p) const {
  // Each centre wheel's fore/aft on a grid every kDpStageCm of travel: the path whose worst instant
  // keeps the most (margin over the requirement, corridor over its least), then the least shortfall
  // summed over the instants, then the least walking. First both wheels together (the other walking
  // as this one does: a robot standing on its centre wheels needs both forward at once, which
  // neither finds alone), then each with the other's path held, one side and then the other
  // (centre_paths_joint searches their pairs where this leaves the plan failing). Searched at the
  // floor speed: the fewest wheels off the ground together that a plan may keep; the speed envelope
  // then lets the robot go faster where they allow. Each wheel's grid is its 5-bar's reach. At a
  // planned stop the robot is at rest: a wheel may re-pose anywhere its reach allows, every pose on
  // the way checked.
  const double started = clock_seconds();
  Plan q = p;
  const int k0 = index(level_from_s_);
  for (int k = k0; k < num_s_; ++k) {
    q.v_cap[k] = q.stop[k] ? q.v_cap[k] : min(cruise_, floor_);
  }
  passes(q);
  compute_timing(q);
  const std::vector<double> &v_dp = q.v;
  const std::vector<int> stages = dp_stages(q, 0, num_s_ - 1);
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  // (Curb.CentreSearchWalk: no walk before the level-in begins, where the executor holds the drive
  // stance's -- one planned there was made all at once as the level-in began -- and, of paths
  // alike, the gentlest.)
  const bool gentle = centre_search_walk_on();
  const int k_walk = gentle ? index(level_in_start_s(q)) : 0;
  struct Cell {
    double score = 0.0;
    double total = 0.0;
    double walk = 0.0;
    /** The walk's squared steps over their travel (Curb.CentreSearchWalk). */
    double energy = 0.0;
    int prev = kNone;
    bool reached = false;
  };
  std::vector<Cell> cells;
  const bool both = centre_[0] != kNone && centre_[1] != kNone;
  for (int sweep = 0; sweep < 3; ++sweep) {
    for (int side = 0; side < 2; ++side) {
      const int leg = centre_[side];
      // The first sweep: both together, searched once (from this side).
      const bool together = sweep == 0 && both;
      if (leg == kNone || (sweep == 0 && (!both || side == 1))) {
        continue;
      }
      const int other = centre_[1 - side];
      const double x0 = centre_x0(side);
      const double other_from = together ? centre_x0(1 - side) - x0 : 0.0;
      // Its grid: where it began, and every kDpStepCm from there over its
      // reach (both wheels' together).
      Vec2d reach = centre_reach_x(side);
      reach = Vec2d(max(reach.x(), x0 - kCentreSpanCm), min(reach.y(), x0 + kCentreSpanCm));
      if (together) {
        const Vec2d r2 = centre_reach_x(1 - side);
        reach = Vec2d(max(reach.x(), r2.x() - other_from), min(reach.y(), r2.y() - other_from));
      }
      const int j0 = max(0, floor_to_int((x0 - reach.x()) / kDpStepCm + 1e-9));
      const int nx = j0 + max(0, floor_to_int((reach.y() - x0) / kDpStepCm + 1e-9)) + 1;
      auto x_of = [&](int j) { return x0 + kDpStepCm * (j - j0); };
      cells.clear();
      cells.resize(count(stages) * nx);
      // The robot at sample k with this wheel at X (the other on its
      // path, or with it).
      auto query_at = [&](int k, double x, double v) {
        InstantQuery qi = query(q, k, 0, 0);
        for (int i = 0; i < n_; ++i) {
          if (i != leg && i != other) {
            qi.airborne |= q.air[k] & (1u << i);
            qi.on_far |= q.far_side[k] & (1u << i);
          }
        }
        bool air = false, far_side = false;
        centre_status(q, leg, k, x, v, air, far_side);
        qi.x[leg] = x;
        qi.airborne |= (air ? 1u : 0u) << leg;
        qi.on_far |= (far_side ? 1u : 0u) << leg;
        if (other != kNone) {
          const double xo = together ? x + other_from : q.x[1 - side][k];
          bool o_air = false, o_far = false;
          centre_status(q, other, k, xo, v, o_air, o_far);
          qi.x[other] = xo;
          qi.airborne |= (o_air ? 1u : 0u) << other;
          qi.on_far |= (o_far ? 1u : 0u) << other;
        }
        // The corners landing as the plan has them (a leg touching down
        // must reach its surface); the centre wheels as they are here.
        qi.touching = (has(q.touch, k) ? q.touch[k] : 0u) & qi.airborne & ~(1u << leg) &
                      (other != kNone ? ~(1u << other) : ~0u);
        return qi;
      };
      for (int s = 0; s < count(stages); ++s) {
        const int k = stages[s];
        const bool dwell = s > 0 && q.stop[stages[s - 1]] && k == stages[s - 1] + 1;
        double v_max = max(kMinTimingSpeed, q.v[k]), v_min = q.v[k];
        if (s > 0) {
          for (int j = stages[s - 1]; j <= k; ++j) {
            v_max = max(v_max, q.v[j]);
            v_min = min(v_min, q.v[j]);
          }
        }
        // About a planned stop the robot is all but at rest: a planted
        // wheel may re-pose aft as well.
        const bool near_rest = q.stops > 0 && v_min < 0.5 * floor_;
        const double stage_cm = s > 0 ? s_at(k) - s_at(stages[s - 1]) : 0.0;
        const double step =
            dwell ? 1e6 : (s > 0 && stages[s - 1] < k_walk ? 0.0 : stage_cm * css / v_max);
        for (int j = 0; j < nx; ++j) {
          const double x = x_of(j);
          const double here = k >= k0 ? dp_score(query_at(k, x, v_dp[k]), b_guess_at(q, k))
                                      : std::numeric_limits<double>::max();
          Cell &c = cells[s * nx + j];
          const double Short = min(here, 0.0);
          if (s == 0) {
            if (j == j0) {
              c.score = here;
              c.total = Short;
              c.reached = true;
            }
            continue;
          }
          const double aft = in_window(leg, q, k, x) || near_rest || dwell
                                 ? step
                                 : min(step, aft_walk_per_cm() * stage_cm);
          for (int pj = 0; pj < nx; ++pj) {
            const Cell &pc = cells[(s - 1) * nx + pj];
            const double dx = kDpStepCm * (j - pj);
            if (!pc.reached || dx > step + 1e-6 || -dx > aft + 1e-6) {
              continue;
            }
            double score = min(pc.score, here);
            const double total = pc.total + Short;
            const double w = pc.walk + abs(dx);
            const double e = gentle ? pc.energy + dx * dx / max(stage_cm, ds_) : 0.0;
            auto less_walk = [&]() {
              return gentle ? w < c.walk - 1e-9 ||
                                  (nearly_equal(w, c.walk, 1e-9) && e < c.energy - 1e-9)
                            : w < c.walk;
            };
            auto better = [&]() {
              return !c.reached || score > c.score + 1e-9 ||
                     (nearly_equal(score, c.score, 1e-9) &&
                      (total > c.total + 1e-9 ||
                       (nearly_equal(total, c.total, 1e-9) && less_walk())));
            };
            if (!better()) {
              continue;
            }
            if (dwell && j != pj && stages[s - 1] >= k0) {
              // The re-pose at rest, at the stop: every pose on the way.
              const int ks = stages[s - 1];
              for (int m = 1; m < kDwellPoseSteps && score > -1e5; m += 2) {
                const double xm = lerp(x_of(pj), x, double(m) / kDwellPoseSteps);
                score = min(score, dp_score(query_at(ks, xm, 0.0), b_guess_at(q, ks)));
              }
              if (!better()) {
                continue;
              }
            }
            c.score = score;
            c.total = total;
            c.walk = w;
            c.energy = e;
            c.prev = pj;
            c.reached = true;
          }
        }
      }
      // The best end -- home if it is as good -- back to the start.
      int best = kNone;
      for (int j = 0; j < nx; ++j) {
        const Cell &c = cells[(count(stages) - 1) * nx + j];
        if (!c.reached) {
          continue;
        }
        const Cell *b = best != kNone ? &cells[(count(stages) - 1) * nx + best] : nullptr;
        const bool same =
            b && nearly_equal(c.score, b->score, 1e-9) && nearly_equal(c.total, b->total, 1e-9);
        const bool less_walk =
            b && (gentle ? c.walk < b->walk - 1e-9 ||
                               (nearly_equal(c.walk, b->walk, 1e-9) && c.energy < b->energy - 1e-9)
                         : c.walk < b->walk);
        if (!b || c.score > b->score + 1e-9 ||
            (nearly_equal(c.score, b->score, 1e-9) && c.total > b->total + 1e-9) ||
            (same && (j == j0 || (best != j0 && less_walk)))) {
          best = j;
        }
      }
      if (best == kNone) {
        continue;
      }
      std::vector<int> path;
      path.resize(count(stages));
      for (int s = count(stages) - 1; s >= 0; --s) {
        path[s] = best;
        best = s > 0 ? cells[s * nx + best].prev : best;
      }
      for (int s = 0; s < count(stages); ++s) {
        const int ka = stages[s];
        const int kb = s + 1 < count(stages) ? stages[s + 1] : num_s_ - 1;
        const double xa = x_of(path[s]);
        const double xb = s + 1 < count(stages) ? x_of(path[s + 1]) : xa;
        for (int k = ka; k <= kb; ++k) {
          // A dwell's re-pose is all made at the stop: the sample after it
          // stands where the robot leaves from.
          const bool step = kb == ka + 1 && q.stop[ka];
          const double a =
              step ? (k == ka ? 0.0 : 1.0) : (kb > ka ? double(k - ka) / (kb - ka) : 0.0);
          q.x[side][k] = lerp(xa, xb, a);
          if (together) {
            q.x[1 - side][k] = q.x[side][k] + other_from;
          }
        }
      }
    }
  }
  p.x[0] = q.x[0];
  p.x[1] = q.x[1];
  p.searched_paths = true;
  time_dp_ += clock_seconds() - started;
}

void Planner::centre_paths_joint(Plan &p, int ka, int kb) const {
  // Both centre wheels' fore/aft searched together over KA..kb, on a grid of their pairs every
  // kDpStepCm within kJointSpanCm of where each stands at KA (and its reach): what a search of one
  // wheel with the other held, or of both alike, cannot find -- one forward as the other goes aft,
  // say. From the paths at KA and back to them at KB; scored as centre_paths_dp, at the floor
  // speed, a planned stop's dwell a re-pose at rest.
  if (centre_[0] == kNone || centre_[1] == kNone) {
    return;
  }
  ka = clamp(ka, 0, num_s_ - 1);
  kb = clamp(kb, ka, num_s_ - 1);
  if (kb - ka < 2) {
    return;
  }
  const double started = clock_seconds();
  Plan q = p;
  const int k0 = index(level_from_s_);
  for (int k = k0; k < num_s_; ++k) {
    q.v_cap[k] = q.stop[k] ? q.v_cap[k] : min(cruise_, floor_);
  }
  passes(q);
  compute_timing(q);
  const std::vector<int> stages = dp_stages(q, ka, kb);
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  // (As centre_paths_dp, Curb.CentreSearchWalk: no walk before the
  // level-in begins, and of pairs of paths alike the gentlest.)
  const bool gentle = centre_search_walk_on();
  const int k_walk = gentle ? index(level_in_start_s(q)) : 0;
  const int l = centre_[0], r = centre_[1];
  double x_from[2], x_to[2];
  int j0[2], nx[2];
  for (int side = 0; side < 2; ++side) {
    x_from[side] = q.x[side][ka];
    x_to[side] = q.x[side][kb];
    const Vec2d reach = centre_reach_x(side);
    const double lo = max(reach.x(), x_from[side] - kJointSpanCm),
                 hi = min(reach.y(), x_from[side] + kJointSpanCm);
    j0[side] = max(0, floor_to_int((x_from[side] - lo) / kDpStepCm + 1e-9));
    nx[side] = j0[side] + max(0, floor_to_int((hi - x_from[side]) / kDpStepCm + 1e-9)) + 1;
  }
  auto x_of = [&](int side, int j) { return x_from[side] + kDpStepCm * (j - j0[side]); };
  const int ns = nx[0] * nx[1];
  struct Cell {
    double score = 0.0;
    double total = 0.0;
    double walk = 0.0;
    double energy = 0.0;
    int prev = kNone;
    bool reached = false;
  };
  std::vector<Cell> cells;
  cells.resize(count(stages) * ns);
  auto query_at = [&](int k, double xl, double xr, double v) {
    InstantQuery qi = query(q, k, 0, 0);
    for (int i = 0; i < n_; ++i) {
      if (i != l && i != r) {
        qi.airborne |= q.air[k] & (1u << i);
        qi.on_far |= q.far_side[k] & (1u << i);
      }
    }
    const double xs[2] = {xl, xr};
    for (int side = 0; side < 2; ++side) {
      const int leg = centre_[side];
      bool air = false, far_side = false;
      centre_status(q, leg, k, xs[side], v, air, far_side);
      qi.x[leg] = xs[side];
      qi.airborne |= (air ? 1u : 0u) << leg;
      qi.on_far |= (far_side ? 1u : 0u) << leg;
    }
    // (As centre_paths_dp: the corners landing as the plan has them.)
    qi.touching = (has(q.touch, k) ? q.touch[k] : 0u) & qi.airborne & ~(1u << l) & ~(1u << r);
    return qi;
  };
  const int last = count(stages) - 1;
  for (int s = 0; s < count(stages); ++s) {
    const int k = stages[s];
    const bool dwell = s > 0 && q.stop[stages[s - 1]] && k == stages[s - 1] + 1;
    double v_max = max(kMinTimingSpeed, q.v[k]), v_min = q.v[k];
    if (s > 0) {
      for (int j = stages[s - 1]; j <= k; ++j) {
        v_max = max(v_max, q.v[j]);
        v_min = min(v_min, q.v[j]);
      }
    }
    const bool near_rest = q.stops > 0 && v_min < 0.5 * floor_;
    const double stage_cm = s > 0 ? s_at(k) - s_at(stages[s - 1]) : 0.0;
    const double step =
        dwell ? 1e6 : (s > 0 && stages[s - 1] < k_walk ? 0.0 : stage_cm * css / v_max);
    for (int jl = 0; jl < nx[0]; ++jl) {
      for (int jr = 0; jr < nx[1]; ++jr) {
        // The first and last stages are the paths' own.
        const bool end = s == 0 || s == last;
        if (end && (s == 0 ? (jl != j0[0] || jr != j0[1]) : (jl != 0 || jr != 0))) {
          continue;
        }
        const double xl = s == last ? x_to[0] : x_of(0, jl);
        const double xr = s == last ? x_to[1] : x_of(1, jr);
        const double here = k >= k0 ? dp_score(query_at(k, xl, xr, q.v[k]), b_guess_at(q, k))
                                    : std::numeric_limits<double>::max();
        Cell &c = cells[s * ns + jl * nx[1] + jr];
        const double Short = min(here, 0.0);
        if (s == 0) {
          c.score = here;
          c.total = Short;
          c.reached = true;
          continue;
        }
        double aft[2];
        for (int side = 0; side < 2; ++side) {
          const double x = side == 0 ? xl : xr;
          aft[side] = in_window(centre_[side], q, k, x) || near_rest || dwell
                          ? step
                          : min(step, aft_walk_per_cm() * stage_cm);
        }
        for (int pl = 0; pl < nx[0]; ++pl) {
          const double dx_l = xl - x_of(0, pl);
          if (dx_l > step + 1e-6 || -dx_l > aft[0] + 1e-6) {
            continue;
          }
          for (int pr = 0; pr < nx[1]; ++pr) {
            const Cell &pc = cells[(s - 1) * ns + pl * nx[1] + pr];
            const double dx_r = xr - x_of(1, pr);
            if (!pc.reached || dx_r > step + 1e-6 || -dx_r > aft[1] + 1e-6) {
              continue;
            }
            double score = min(pc.score, here);
            const double total = pc.total + Short;
            const double w = pc.walk + abs(dx_l) + abs(dx_r);
            const double e =
                gentle ? pc.energy + (dx_l * dx_l + dx_r * dx_r) / max(stage_cm, ds_) : 0.0;
            auto less_walk = [&]() {
              return gentle ? w < c.walk - 1e-9 ||
                                  (nearly_equal(w, c.walk, 1e-9) && e < c.energy - 1e-9)
                            : w < c.walk;
            };
            auto better = [&]() {
              return !c.reached || score > c.score + 1e-9 ||
                     (nearly_equal(score, c.score, 1e-9) &&
                      (total > c.total + 1e-9 ||
                       (nearly_equal(total, c.total, 1e-9) && less_walk())));
            };
            if (!better()) {
              continue;
            }
            if (dwell && (abs(dx_l) > 1e-9 || abs(dx_r) > 1e-9) && stages[s - 1] >= k0) {
              const int ks = stages[s - 1];
              for (int m = 1; m < kDwellPoseSteps && score > -1e5; m += 2) {
                const double a = double(m) / kDwellPoseSteps;
                score =
                    min(score,
                        dp_score(query_at(ks, x_of(0, pl) + a * dx_l, x_of(1, pr) + a * dx_r, 0.0),
                                 b_guess_at(q, ks)));
              }
              if (!better()) {
                continue;
              }
            }
            c.score = score;
            c.total = total;
            c.walk = w;
            c.energy = e;
            c.prev = pl * nx[1] + pr;
            c.reached = true;
          }
        }
      }
    }
  }
  const Cell &end = cells[last * ns];
  if (!end.reached) {
    time_dp_ += clock_seconds() - started;
    return;
  }
  std::vector<int> path;
  path.resize(count(stages));
  int cur = 0;
  for (int s = last; s >= 0; --s) {
    path[s] = cur;
    cur = s > 0 ? cells[s * ns + cur].prev : cur;
  }
  for (int s = 0; s < last; ++s) {
    const int sa = stages[s], sb = stages[s + 1];
    for (int side = 0; side < 2; ++side) {
      const int ja = side == 0 ? path[s] / nx[1] : path[s] % nx[1];
      const int jb = side == 0 ? path[s + 1] / nx[1] : path[s + 1] % nx[1];
      const double xa = s == 0 ? x_from[side] : x_of(side, ja);
      const double xb = s + 1 == last ? x_to[side] : x_of(side, jb);
      for (int k = sa; k <= sb; ++k) {
        const bool step = sb == sa + 1 && q.stop[sa];
        const double a = step ? (k == sa ? 0.0 : 1.0) : double(k - sa) / max(1, sb - sa);
        p.x[side][k] = lerp(xa, xb, a);
      }
    }
  }
  time_dp_ += clock_seconds() - started;
}

bool Planner::height_path(Plan &p) const {
  // At every sample from the level-in on: the corridor of chassis heights (every leg reaching, the
  // belly clear) and, where the margin does not hold across all of it, the part of it that has it,
  // around its best. Then a path through them, no faster than base_height_speed at the planned
  // speed, as near their middles as it may.
  const double started = clock_seconds();
  p.why_at.clear();
  const int k0 = index(level_from_s_);
  const int count = num_s_ - k0;
  std::vector<Vec2d> bands;
  std::vector<double> up, down, wish;
  bands.resize(count);
  up.assign(count, 0.0);
  down.assign(count, 0.0);
  wish.resize(count);
  // (What rising and lowering early keep each sample's wish under and over,
  // inside its corridor: the steadied path keeps to them too.)
  std::vector<double> wish_ceil, wish_floor;
  wish_ceil.assign(count, std::numeric_limits<double>::max());
  wish_floor.assign(count, -std::numeric_limits<double>::max());
  const double bh = max(0.1, static_cast<double>(t_.base_height_speed));
  bool ok = true;
  auto holds = [&](const InstantQuery &q, const InstantResult &r, double b) {
    InstantResult x = r;
    m_.pose_at(q, b, x);
    return x.reach && x.margin >= req_for(q) - 1e-9;
  };
  for (int c = 0; c < count; ++c) {
    const int k = k0 + c;
    const InstantQuery q = query(p, k, p.air[k], p.far_side[k]);
    if (c > 0) {
      const double v = max(kMinTimingSpeed, max(p.v[k], p.v[k - 1]));
      // At rest at a planned stop the chassis may move as far as it likes. While a wheel touches
      // down and takes load, and kLandingSettleSeconds after, only a share of base_height_speed: a
      // leg just set down has to turn from going down to following the chassis, and a chassis that
      // moves fast then has it push the base over.
      up[c] = down[c] = is_dwell(p, k) ? 1e6 : ds_ * bh / v;
      if (!is_dwell(p, k)) {
        const double s = s_at(k);
        const double lift = lift_height_share();
        for (const WheelPlan &w : p.wheels) {
          if (s >= w.s_down - v * landing_approach_seconds() - 0.5 * ds_ &&
              s <= w.s_loaded + v * kLandingSettleSeconds) {
            up[c] = down[c] = ds_ * bh * kLandingHeightShare / v;
            break;
          }
          if (lift > 0.0 && !w.held_from_start && s >= w.s_lift_start - 0.5 * ds_ &&
              s <= w.s_clear) {
            // (Development, lift_height_share: while a wheel unloads the
            // chassis moves slower too.)
            up[c] = down[c] = min(up[c], ds_ * bh * lift / v);
          }
        }
      }
    }
    if (p.fail[k] == Fail::STATIC || p.fail[k] == Fail::SLOW) {
      // Known to fail already: carried through on the legs' reach alone,
      // so that the rest of the path is still planned.
      ++work_;
      const InstantResult r0 = m_.evaluate(q, b_guess_at(p, k));
      const bool band = r0.lo <= r0.hi;
      bands[c] = band ? Vec2d(r0.lo, min(r0.hi, r0.lo + 80.0)) : Vec2d(-1e6, 1e6);
      wish[c] = band ? 0.5 * (bands[c].x() + bands[c].y()) : b_guess_at(p, k);
      p.b_lo[k] = r0.lo;
      p.b_hi[k] = r0.hi;
      continue;
    }
    const std::uint64_t key = instant_key(q, b_guess_at(p, k));
    double lo = 0.0, hi = 0.0;
    const Vec2d *found = find_in(band_memo_, key);
    found = found || !parent_ ? found : find_in(parent_->band_memo_, key);
    if (found) {
      lo = found->x();
      hi = found->y();
    } else {
      InstantResult r;
      const bool any = feasible(q, b_guess_at(p, k), &r);
      lo = r.lo;
      hi = min(r.hi, r.lo + 80.0);
      if (!any || !(holds(q, r, lo) && holds(q, r, hi))) {
        if (any) {
          // Out from the best height while the margin holds, 0.5 cm
          // steps.
          const double best = r.b;
          double a = best, z = best;
          while (a - 0.5 >= lo - 1e-9 && holds(q, r, a - 0.5)) {
            a -= 0.5;
          }
          while (z + 0.5 <= hi + 1e-9 && holds(q, r, z + 0.5)) {
            z += 0.5;
          }
          lo = a;
          hi = z;
        } else {
          hi = lo - 1.0;
        }
      }
      band_memo_[key] = Vec2d(lo, hi);
    }
    p.b_lo[k] = lo;
    p.b_hi[k] = hi;
    if (hi - lo < t_.min_corridor_cm - 1e-9) {
      if (p.fail[k] == Fail::NONE) {
        p.fail[k] = Fail::HEIGHT;
      }
      ok = false;
      const double mid = 0.5 * (lo + hi);
      lo = hi = mid;
    }
    bands[c] = Vec2d(lo, hi);
    wish[c] = 0.5 * (lo + hi);
    if (q.touching != 0) {
      // A leg touching down bounds the chassis from above only where it
      // must reach: the path aims where it would without it, kept inside.
      InstantQuery q0 = q;
      q0.touching = 0;
      ++work_;
      const InstantResult r0 = m_.evaluate(q0, b_guess_at(p, k));
      if (r0.lo <= r0.hi) {
        wish[c] = clamp(0.5 * (r0.lo + min(r0.hi, r0.lo + 80.0)), lo, hi);
      }
    }
  }
  // Rising early (Curb.RiseEarly): the chassis is asked up to the
  // most any sample up to the last landing wishes, from the level-in on
  // -- within each sample's own corridor -- so that it rises on every
  // wheel before the first lift and holds there through the crossing
  // rather than rising under each lift. After the last landing it settles
  // as before. Down a curb, with Curb.LowerEarly, it lowers early
  // instead (below).
  const bool lower_early = ok && !m_.is_climb() && lower_early_on();
  // From the drive stance's own height (B0) where the level-in begins (Curb.RiseFromStance), so the
  // chassis leaves the stance evenly rather than stepping to the level-in's target in the level-in
  // (a quick jolt of the base and the rider): down a curb the lowering ramp starts there; up a curb
  // the level-in alone does, the rise after it as before. Off: from the level-in's target (the
  // first sample).
  const bool from_stance = rise_from_stance_on();
  const double s_in = from_stance ? min(level_in_start_s(p), s_at(k0)) : s_at(k0);
  auto ramp_at = [&](int c, double b_from, int c_to, double b_to) {
    const double span = s_at(k0 + c_to) - s_in;
    const double u = span > 1e-6 ? clamp((s_at(k0 + c) - s_in) / span, 0.0, 1.0) : 1.0;
    return b_from + (b_to - b_from) * u;
  };
  if (ok && rise_early_on() && !lower_early) {
    double last_loaded = level_from_s_;
    for (const WheelPlan &w : p.wheels) {
      last_loaded = max(last_loaded, w.s_loaded);
    }
    // The level-in's own target (the first sample) is left as it was: the rise runs from there, not
    // jumped in the level-in; and it keeps kRiseSlackCm under a corridor's top where it can, so the
    // legs are not sent to the edge of their reach. With plant_on_hold, no higher than the lifted
    // wheels, set down on their own surface, could still reach (a halt sets them down; a leg short
    // of the ground then is a fault), kRiseSlackCm under that too. Without it a halt holds every
    // leg where it is -- a corner carried up in the drive stance stays up -- and the rise need not
    // wait for the fronts to be over the curb.
    const int c_end = clamp(index(last_loaded) - k0, 0, count - 1);
    std::vector<double> own;
    own.resize(c_end + 1);
    for (int c = 0; c <= c_end; ++c) {
      own[c] = wish[c];
    }
    double need = wish[c_end];
    for (int c = c_end - 1; c >= 1; --c) {
      const int k = k0 + c;
      need = max(need, wish[c]);
      double top = max(0.5 * (bands[c].x() + bands[c].y()), bands[c].y() - kRiseSlackCm);
      if (t_.plant_on_hold && p.air[k] != 0) {
        // (The lifted wheels set down on the near side: a halt short of
        // the window sets them down there.)
        InstantQuery q0 = query(p, k, 0u, p.far_side[k] & ~p.air[k]);
        ++work_;
        InstantResult r0;
        if (feasible(q0, b_guess_at(p, k), &r0) && r0.lo <= r0.hi) {
          top = min(top, max(bands[c].x(), r0.hi - kRiseSlackCm));
        }
      }
      wish[c] = clamp(need, bands[c].x(), top);
      wish_ceil[c] = top;
    }
    // A ramp rather than a step: the chassis rises evenly from the level-in's height to the
    // crossing's over the stretch before the first sample that wants that height of its own (each
    // sample still at least what it wants itself), so that it rises at the gentlest pace the
    // approach allows rather than at base_height_speed at once -- a fast rise on the planted legs
    // pitches the base.
    int c_need = c_end;
    for (int c = 1; c <= c_end; ++c) {
      if (own[c] >= wish[c] - 0.5) {
        c_need = c;
        break;
      }
    }
    // (From the stance, down a curb, the first sample too, each no lower
    // than kRiseSlackCm over its corridor's floor -- or its own wish, when
    // that is lower -- rather than its own wish; nor higher than the
    // crossing's height or the ramp, whichever is the more. Up a curb the
    // ramp is left as it was from the first sample on -- a ramp from the
    // stance would carry the chassis lower to the first lifts and landings
    // -- and only the level-in before it is taken from the stance, below.)
    const bool ramp_from_stance = from_stance && !m_.is_climb();
    for (int c = ramp_from_stance ? 0 : 1; c < c_need; ++c) {
      if (ramp_from_stance) {
        const double ramp = ramp_at(c, b0_, c_need, wish[c_need]);
        const double at_least = min(own[c], bands[c].x() + kRiseSlackCm);
        const double at_most = max(bands[c].x(), max(wish[c], min(ramp, bands[c].y())));
        wish[c] = clamp(max(ramp, at_least), bands[c].x(), at_most);
        continue;
      }
      const double ramp =
          own[0] + (wish[c_need] - own[0]) * static_cast<double>(c) / static_cast<double>(c_need);
      wish[c] = clamp(max(ramp, own[c]), bands[c].x(), max(bands[c].x(), wish[c]));
    }
  }
  // Lowering early (Curb.LowerEarly), rising early's mirror down a curb: the chassis is asked down
  // to the least any sample up to the last landing wishes -- within each sample's own corridor,
  // kRiseSlackCm over its floor where it can -- so that it lowers on the wheels still on the top,
  // before the first goes over the edge, and rides low through the crossing, rather than lowering
  // under each landing (where it moves at only kLandingHeightShare of base_height_speed). A halt
  // sets the lifted wheels down, which a lower chassis only makes easier to reach, so with
  // plant_on_hold it bounds nothing here.
  if (lower_early) {
    double last_loaded = level_from_s_;
    for (const WheelPlan &w : p.wheels) {
      last_loaded = max(last_loaded, w.s_loaded);
    }
    const int c_end = clamp(index(last_loaded) - k0, 0, count - 1);
    std::vector<double> own;
    own.resize(c_end + 1);
    for (int c = 0; c <= c_end; ++c) {
      own[c] = wish[c];
    }
    double need = wish[c_end];
    for (int c = c_end - 1; c >= 1; --c) {
      need = min(need, wish[c]);
      const double bottom = min(0.5 * (bands[c].x() + bands[c].y()), bands[c].x() + kRiseSlackCm);
      wish[c] = clamp(need, bottom, bands[c].y());
      wish_floor[c] = bottom;
    }
    // A ramp, as rising: the chassis lowers evenly from the level-in's height over the stretch
    // before the first sample that wants the height of its own (each sample still at most what it
    // wants itself).
    int c_need = c_end;
    for (int c = 1; c <= c_end; ++c) {
      if (own[c] <= wish[c] + 0.5) {
        c_need = c;
        break;
      }
    }
    // (From the stance, the mirror of rising's.)
    for (int c = from_stance ? 0 : 1; c < c_need; ++c) {
      if (from_stance) {
        const double ramp = ramp_at(c, b0_, c_need, wish[c_need]);
        const double at_most = max(own[c], bands[c].y() - kRiseSlackCm);
        const double at_least = min(bands[c].y(), min(wish[c], max(ramp, bands[c].x())));
        wish[c] = clamp(min(ramp, at_most), at_least, bands[c].y());
        continue;
      }
      const double ramp =
          own[0] + (wish[c_need] - own[0]) * static_cast<double>(c) / static_cast<double>(c_need);
      wish[c] = clamp(min(ramp, own[c]), min(bands[c].y(), wish[c]), bands[c].y());
    }
  }
  bool path_found = false;
  if (ok) {
    std::vector<double> path;
    int stuck = kNone;
    path_found = rate_path(bands, up, down, kNoValue, wish, path, stuck);
    // Nothing given back at once (Curb.HeightSteadySeconds): the wishes above follow each
    // sample's own corridor, which widens for the moment a pair of wheels is in the air and narrows
    // again as they come down, and the path rose into it and fell back -- a few cm up and down
    // under the rider within a fraction of a second. Up a curb a rise is kept (it has the lifting
    // wheels clear sooner, and the chassis is on its way up anyway) and the dip after it filled;
    // down a curb a lowering is. No sample is moved nearer its corridor's edge than kRiseSlackCm,
    // or than its middle where the corridor is narrower than twice that (a path already nearer
    // stays where it is): a narrow corridor's middle is where the legs have their reach and the
    // pose its margin, and a chassis levelled onto its floor through a landing left the wheels just
    // landed lightly loaded as the next pair lifted. Nor past what rising or lowering early kept
    // its wish to. The levelled path is run through the rates once more; where that does not go (it
    // should), the path stays as it was.
    const double steady = height_steady_seconds();
    if (path_found && steady > 0.0) {
      std::vector<double> seconds, level, path2;
      seconds.resize(count);
      for (int c = 0; c < count; ++c) {
        const int k = k0 + c;
        // (At rest at a planned stop the chassis may move as it likes: a
        // stop is a window of its own.)
        seconds[c] =
            is_dwell(p, k) ? steady : ds_ / max(kMinTimingSpeed, max(p.v[k], p.v[max(0, k - 1)]));
      }
      std::vector<Vec2d> limits;
      limits.resize(count);
      for (int c = 0; c < count; ++c) {
        const double inset = min(kRiseSlackCm, 0.5 * max(0.0, bands[c].y() - bands[c].x()));
        const double lo = min(path[c], max(bands[c].x() + inset, wish_floor[c]));
        const double hi = max(path[c], min(bands[c].y() - inset, wish_ceil[c]));
        limits[c] = Vec2d(lo, max(lo, hi));
      }
      steady_path(path, seconds, steady, m_.is_climb(), limits, level);
      int stuck2 = kNone;
      // (Through the corridor, not the limits: where the limits step from one sample to the next
      // the rates can carry the path a little past them, toward a corridor's edge. Held inside the
      // limits instead, the path changed on graded climbs, whose rear lift is touchy, and one of
      // them rocked at half the starts tried; this way it did at none.)
      if (rate_path(bands, up, down, kNoValue, level, path2, stuck2)) {
        path = std::move(path2);
      }
    }
    if (path_found) {
      for (int c = 0; c < count; ++c) {
        p.b[k0 + c] = path[c];
      }
      // Before it, the level-in: held at its target -- or from the stance (from_stance, with a ramp
      // running), at the stance's height until the level-in begins and then evenly on to the first
      // sample's.
      const bool ramped = from_stance && (rise_early_on() || lower_early);
      const double span = s_at(k0) - s_in;
      for (int k = 0; k < k0; ++k) {
        if (!ramped || span <= 1e-6) {
          p.b[k] = path[0];
        } else {
          p.b[k] = lerp(b0_, path[0], clamp((s_at(k) - s_in) / span, 0.0, 1.0));
        }
      }
    } else {
      const int k = k0 + max(0, stuck);
      if (p.fail[k] == Fail::NONE) {
        p.fail[k] = Fail::HEIGHT;
      }
      p.fail_why = text("the corridor of chassis heights moves faster than BaseHeightSpeed lets "
                        "the chassis follow at %.0f cm",
                        s_at(k));
      p.why_at[k] = p.fail_why;
    }
  }
  if (!path_found) {
    // Still a guess at every sample, for the next round's geometry.
    for (int c = 0; c < count; ++c) {
      p.b[k0 + c] = wish[c];
    }
  }
  time_height_ += clock_seconds() - started;
  return path_found;
}

void Planner::settle(Plan &p) const {
  // After the last wheel has taken load the centre wheels walk home (within center_shift_speed) --
  // already in the knot paths; the search's may end anywhere.
  double last = 0.0;
  for (const WheelPlan &w : p.wheels) {
    last = max(last, w.s_loaded);
  }
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  for (int side = 0; side < 2; ++side) {
    if (centre_[side] == kNone) {
      continue;
    }
    const double x0 = centre_x0(side);
    for (int k = index(last) + 1; k < num_s_; ++k) {
      const double v = max(kMinTimingSpeed, max(p.v[k], p.v[k - 1]));
      const double step = min(ds_ * css / v, aft_walk_per_cm() * ds_);
      p.x[side][k] = p.x[side][k - 1] + clamp(x0 - p.x[side][k - 1], -step, ds_ * css / v);
    }
  }
}

bool Planner::verify_plan(Plan &p) const {
  const double started = clock_seconds();
  const int k0 = index(level_from_s_);
  const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
  const double bh = max(0.1, static_cast<double>(t_.base_height_speed));
  const double rate = max(0.1, static_cast<double>(t_.tilt_rate_deg_per_sec));
  const double tilt_acc = max(0.1, static_cast<double>(t_.tilt_accel_deg_per_sec2));
  const double dec = max(1.0, static_cast<double>(t_.deceleration));
  const double entry = max(0.0, in_.entry_speed_cm_s);
  bool ok = true;
  auto fail = [&](int k, const std::string &why) {
    if (p.fail[k] == Fail::NONE) {
      p.fail[k] = Fail::VERIFY;
    }
    if (!p.why_at.contains(k)) {
      p.why_at[k] = why;
    }
    if (ok) {
      p.fail_why = why;
    }
    ok = false;
  };
  // A pose: reaching, inside its margin and its corridor.
  auto check_pose = [&](int k, const InstantQuery &q, double b, const char *what) {
    ++work_;
    const InstantResult r = m_.evaluate(q, b, true);
    if (!r.reach) {
      fail(k, text("%s: a leg cannot reach at %.0f cm", what, s_at(k)));
    } else if (r.margin < req_for(q) - 1e-6) {
      fail(k, text("%s: the margin is %.2f cm at %.0f cm (%.1f at least)", what, r.margin, s_at(k),
                   req_for(q)));
    } else if (b < r.lo - 1e-6 || b > r.hi + 1e-6) {
      fail(k, text("%s: the chassis height leaves its corridor at %.0f cm", what, s_at(k)));
    }
  };
  const int k_rise = rise_end(p);
  const std::vector<std::uint8_t> at_stop = stop_runs(p);
  for (int k = k0; k < num_s_; ++k) {
    const InstantQuery q = query(p, k, p.air[k], p.far_side[k]);
    ++work_;
    const InstantResult r = m_.evaluate(q, p.b[k], true);
    p.margin[k] = r.margin;
    p.seat_x[k] = r.seat_x;
    if (has(p.seat_band, k) && !has(p.seat_fix, k)) {
      p.seat_band[k] = r.seat_band;
    }
    if (k == k0) {
      // The approach's samples, before the level-in, are not evaluated: their seat is the
      // crossing's first, so the approach holds the seat where the crossing begins with it (its
      // stance) rather than moving it to the zero pose and back.
      for (int j = 0; j < k0; ++j) {
        p.seat_x[j] = r.seat_x;
      }
    }
    if (!r.reach) {
      fail(k, text("a leg cannot reach at %.0f cm", s_at(k)));
    }
    // (The instant's own sets: a centre wheel carrying for its rear's lift
    // is down there.)
    if (is_forbidden_set(in_.model, q.airborne, m_.is_climb())) {
      fail(k, text("a set the gait never lifts together is off the ground at %.0f cm", s_at(k)));
    }
    if (r.margin < req_for(q) - 1e-6) {
      fail(k,
           text("the margin is %.2f cm at %.0f cm (%.1f at least)", r.margin, s_at(k), req_for(q)));
    }
    if (p.b[k] < r.lo - 1e-6 || p.b[k] > r.hi + 1e-6) {
      fail(k, text("the chassis height leaves its corridor at %.0f cm", s_at(k)));
    }
    if (p.b_hi[k] - p.b_lo[k] < t_.min_corridor_cm - 1e-6) {
      fail(k, text("the corridor is %.2f cm at %.0f cm (%.1f at least)", p.b_hi[k] - p.b_lo[k],
                   s_at(k), t_.min_corridor_cm));
    }
    // Stopped only at a planned stop; under the floor only there, or where
    // a slow crossing is allowed.
    if (k >= k_rise && !at_stop[k] && p.v[k] <= kStopSpeedCmS + 1e-6) {
      fail(k, text("the robot comes to rest at %.0f cm (%.1f cm/s) without a planned stop", s_at(k),
                   p.v[k]));
    } else if (k >= k_rise && !t_.allow_slow_crossing && !at_stop[k] && p.v[k] < floor_ - 1e-6) {
      fail(k, text("the speed is %.1f cm/s at %.0f cm, under the floor %.1f", p.v[k], s_at(k),
                   floor_));
    }
    // No loaded wheel inside its keep-off window.
    for (int i = 0; i < n_; ++i) {
      if ((p.air[k] >> i) & 1u) {
        continue;
      }
      const double d = m_.distance_past(i, s_at(k), r.leg_x[i]);
      if (d > d_up_[i] + 1e-6 && d < d_down_[i] - 1e-6) {
        fail(k, text("the '%s' wheel is loaded %.1f cm past the edge, inside its keep-off window "
                     "%.1f..%.1f, at %.0f cm",
                     leg_name(i), d, d_up_[i], d_down_[i], s_at(k)));
      }
    }
    if (k <= k0) {
      continue;
    }
    if (is_dwell(p, k)) {
      // A planned stop: at rest at k - 1 while the centre wheels and the chassis move to where it
      // leaves from, the wheels off the ground as they came to rest (any lift for leaving begins
      // after); every pose on the way, and that one, stands there.
      const int ks = k - 1;
      for (int m = 1; m <= kDwellPoseSteps; ++m) {
        const double a = double(m) / kDwellPoseSteps;
        InstantQuery qd = query(p, ks, p.air[ks], p.far_side[ks]);
        for (int side = 0; side < 2; ++side) {
          if (centre_[side] != kNone) {
            qd.x[centre_[side]] = lerp(p.x[side][ks], p.x[side][k], a);
          }
        }
        check_pose(ks, qd, lerp(p.b[ks], p.b[k], a), "re-posing at the planned stop");
      }
      continue;
    }
    const double v = max(kMinTimingSpeed, max(p.v[k], p.v[k - 1]));
    if (abs(p.b[k] - p.b[k - 1]) > ds_ * bh / v + 1e-6) {
      fail(k, text("the chassis height changes faster than BaseHeightSpeed at %.0f cm", s_at(k)));
    }
    for (int side = 0; side < 2; ++side) {
      const int leg = centre_[side];
      if (leg == kNone) {
        continue;
      }
      const double dx = p.x[side][k] - p.x[side][k - 1];
      const bool air = ((p.air[k] >> leg) & 1u) && ((p.air[k - 1] >> leg) & 1u);
      // Within center_shift_speed; a planted wheel aft no faster than kMaxAftWalkPerCm of the
      // travel, but about a planned stop, all but at rest, it may re-pose aft as fast as forward.
      const bool at_rest = at_stop[k] && at_stop[k - 1] && min(p.v[k], p.v[k - 1]) < 0.5 * floor_;
      const double aft_most =
          air || at_rest ? ds_ * css / v : min(ds_ * css / v, aft_walk_per_cm() * ds_);
      if (dx > ds_ * css / v + 1e-6 || -dx > aft_most + 1e-6) {
        fail(k,
             text("the '%s' wheel walks faster than allowed at %.0f cm", leg_name(leg), s_at(k)));
      }
    }
  }
  // From the speed it enters at the robot brakes no harder than
  // Deceleration: no plan asks it to be slower sooner.
  for (int k = 0; k < num_s_; ++k) {
    const double least = sqrt(max(0.0, entry * entry - 2.0 * dec * s_at(k)));
    if (p.v[k] < least - 0.01) {
      fail(max(k, k0), text("from the speed it enters at, %.1f cm/s, the robot cannot brake to "
                            "%.1f cm/s by %.0f cm (Deceleration %.0f)",
                            entry, p.v[k], s_at(k), dec));
      break;
    }
  }
  // The tilt: the base turning -- pitch and roll together -- within tilt_rate_deg_per_sec and
  // tilt_accel_deg_per_sec2 in time at the planned speed, wherever it is planned (its easing may
  // begin in the level-in); held, not changing, through a planned stop.
  Vec2d last_rate = Vec2d{};
  double last_dt = 0.0;
  for (int k = 1; k < num_s_; ++k) {
    const double dt = step_seconds(p, k);
    const Vec2d step(p.pitch[k] - p.pitch[k - 1], p.roll[k] - p.roll[k - 1]);
    const bool stop = p.stop[k] || p.stop[k - 1];
    const Vec2d r = step / dt;
    if (stop && length(step) > 1e-9) {
      fail(max(k, k0), text("the tilt changes through the planned stop at %.0f cm", s_at(k)));
    }
    if (length(r) > rate * (1.0 + 1e-6) + 1e-6) {
      fail(max(k, k0), text("the base turns faster than TiltRateDegPerSec at %.0f cm (%.2f deg/s)",
                            s_at(k), length(r)));
    }
    if (k > 1) {
      const double a = length((r - last_rate) / (0.5 * (dt + last_dt)));
      if (a > tilt_acc * (1.0 + 1e-6) + 1e-6) {
        fail(max(k, k0), text("the base's turn rate changes faster than TiltAccelDegPerSec2 at "
                              "%.0f cm (%.2f deg/s^2)",
                              s_at(k), a));
      }
    }
    last_rate = r;
    last_dt = dt;
  }
  // And never inclined more than max_planned_tilt_deg -- its total tilt, not pitch and roll each --
  // the easings included (an easing between two tilts runs along the straight way between them,
  // which leans no further than the more inclined; a hold run into by a tight easing, and the
  // level-in's, are checked here all the same).
  const double max_incl = max(0.0, static_cast<double>(t_.max_planned_tilt_deg));
  for (int k = 0; k < num_s_; ++k) {
    const double incl = inclination_deg(p.pitch[k], p.roll[k]);
    if (incl > max_incl + 1e-6) {
      fail(max(k, k0), text("the base is inclined %.2f deg at %.0f cm (%+.2f pitch, %+.2f roll), "
                            "over MaxPlannedTiltDeg %.2f",
                            incl, s_at(k), p.pitch[k], p.roll[k], max_incl));
      break;
    }
  }
  // Holding its speed through the level-in where its stance can only keep
  // the margin at a steady speed.
  for (int k = 0; hold_through_level_in_ && k <= k0; ++k) {
    if (abs(p.v[k] - in_.entry_speed_cm_s) > 0.01) {
      fail(k0, text("the drive stance cannot brake or speed up (%.2f cm inside its wheels so, %.1f "
                    "at least), but the plan changes the speed to %.1f cm/s at %.0f cm, before the "
                    "level-in ends at %.0f cm",
                    stance_margin_, req_, p.v[k], s_at(k), level_from_s_));
      break;
    }
  }
  // The level-in, from the drive stance to the first level pose: its
  // least margin by a straight move (reported).
  measure_level_in(p);
  p.verified = ok;
  time_verify_ += clock_seconds() - started;
  return ok;
}

void Planner::measure_level_in(const Plan &p) const {
  // The level-in from the drive stance -- legs where they are, the base at its measured attitude --
  // to the plan's first level pose, taken as a straight move of legs and base together, the wheels
  // on the ground those down in both and one coming down once within half a centimetre of its
  // surface: its least margin, braking and speeding up (holding its speed, or standing still:
  // without). Reported, not required: how the legs are ordered through it is the executor's (its
  // Prepare), and a straight move is the worst of them for a wheel coming down.
  const int k0 = index(level_from_s_);
  ++work_;
  const InstantResult r = m_.evaluate(query(p, k0, p.air[k0], p.far_side[k0]), p.b[k0], true);
  SmallVector<Vec2d, kMaxPlanLegs> from, to, xz;
  std::uint32_t down = 0, lowered = 0;
  for (int i = 0; i < n_; ++i) {
    from.push_back(in_.legs[i].measured);
    to.push_back(Vec2d(r.leg_x[i], r.leg_z[i]));
    const bool up_at_k0 = (p.air[k0] >> i) & 1u;
    down |= (!in_.legs[i].off_ground && !up_at_k0 ? 1u : 0u) << i;
    lowered |= (in_.legs[i].off_ground && !up_at_k0 ? 1u : 0u) << i;
  }
  xz.resize(n_);
  const double s_from = level_in_at_rest_ ? 0.0 : march_back(p, level_from_s_, level_in_seconds_);
  const bool steady = level_in_at_rest_ || hold_through_level_in_;
  level_in_margin_cm_ = std::numeric_limits<double>::max();
  for (int m = 0; m <= kLevelInPoseSteps; ++m) {
    const double u = double(m) / kLevelInPoseSteps;
    const double s = level_in_at_rest_ ? 0.0 : lerp(s_from, level_from_s_, u);
    const double b = lerp(b0_, p.b[k0], u);
    const double pitch = lerp(in_.attitude_deg.x(), p.pitch[k0], u);
    const double roll = lerp(in_.attitude_deg.y(), p.roll[k0], u);
    std::uint32_t support = down;
    for (int i = 0; i < n_; ++i) {
      xz[i] = lerp(from[i], to[i], u);
      if (((lowered >> i) & 1u) &&
          xz[i].y() <= m_.leg_z_on_surface(i, s, xz[i].x(), b, pitch, roll, false) + 0.5) {
        support |= 1u << i;
      }
    }
    level_in_margin_cm_ =
        min(level_in_margin_cm_, m_.pose_margin_at(xz, support, 0, s, b, pitch, roll, !steady));
  }
}

void Planner::evaluate(Plan &p, bool search_x, bool joint) const {
  // Rounds of: the speed with these paths, the centre wheels' paths with this speed (when searching
  // them), the chassis height; the corners' fore/aft follow their heights and the centre wheels'
  // windows their paths, so the geometry is taken again each round.
  for (int round = 0; round < 2; ++round) {
    speed_envelope(p);
    if (search_x) {
      centre_paths_dp(p);
      speed_envelope(p);
    }
    settle(p);
    p.height_ok = height_path(p);
    p.built = true;
  }
  speed_envelope(p);
  p.height_ok = height_path(p);
  verify_plan(p);
  p.first_fail = first_fail_of(p);
  if (joint && search_x && !is_ok(p) && centre_[0] != kNone && centre_[1] != kNone) {
    // Where it still fails: both centre wheels searched together about
    // each stretch, kept if it fails less.
    Plan j = p;
    for (const IndexRange &r : fail_ranges(j)) {
      const int pad = round_to_int(kJointPadCm / ds_);
      centre_paths_joint(j, max(0, r.first - pad), min(num_s_ - 1, r.last + pad));
    }
    for (int round = 0; round < 2; ++round) {
      speed_envelope(j);
      settle(j);
      j.height_ok = height_path(j);
    }
    speed_envelope(j);
    j.height_ok = height_path(j);
    verify_plan(j);
    j.first_fail = first_fail_of(j);
    // Kept only where it finds a level plan: a plan that still fails is a base for the tilt and the
    // stops, which take their stretches from it, and fewer failing samples there is not a better
    // one.
    if (is_ok(j)) {
      p = std::move(j);
    }
  }
}

std::vector<IndexRange> Planner::fail_ranges(const Plan &p) const {
  std::vector<IndexRange> out;
  const int merge = round_to_int(kMergeFailCm / ds_);
  for (int k = 0; k < num_s_; ++k) {
    if (p.fail[k] == Fail::NONE) {
      continue;
    }
    if (count(out) > 0 && k - out.back().last <= merge) {
      out.back().last = k;
    } else {
      out.push_back(IndexRange(k, k));
    }
  }
  return out;
}

bool Planner::apply_tilt(Plan &p, std::span<const IndexRange> ranges, std::span<const Vec2d> tilts,
                         std::vector<TiltGap> *out_tight, std::span<const std::uint8_t> modes,
                         double rate_share) const {
  // Each stretch's tilt held over it, eased between stretches and from and back to level on
  // S-curves in time at the planned speed (tilt_profile): never a jump, never a rate over
  // tilt_rate_deg_per_sec nor its change over tilt_accel_deg_per_sec2 where an easing has the time;
  // where one has not, out_tight says how slow the robot must go over it.
  std::vector<double> seconds, s;
  seconds.resize(num_s_);
  s.resize(num_s_);
  double time = 0.0;
  for (int k = 0; k < num_s_; ++k) {
    time += k > 0 ? step_seconds(p, k) : 0.0;
    seconds[k] = time;
    s[k] = s_at(k);
  }
  std::vector<TiltHold> holds;
  for (int r = 0; r < count(ranges) && r < count(tilts); ++r) {
    holds.push_back({ranges[r].first, ranges[r].last, tilts[r]});
  }
  std::vector<Vec2d> tilt;
  const bool fits = tilt_profile(
      seconds, s, holds, max(0.1, rate_share * static_cast<double>(t_.tilt_rate_deg_per_sec)),
      max(0.1, static_cast<double>(t_.tilt_accel_deg_per_sec2)), tilt, out_tight, modes);
  for (int k = 0; k < num_s_; ++k) {
    p.pitch[k] = tilt[k].x();
    p.roll[k] = tilt[k].y();
  }
  return fits;
}

Planner::Plan Planner::at_floor(const Plan &base) const {
  // At the floor speed -- the least a crossing may slow to, so the fewest wheels off the ground
  // together -- the samples that do not stand: those a tilt (or a stop) is for. (Where a plan
  // failed only for its speeds, paths or heights, neither is what it needs.)
  Plan p = base;
  const int k0 = index(level_from_s_);
  for (int k = k0; k < num_s_; ++k) {
    p.v_cap[k] = min(cruise_, floor_);
  }
  passes(p);
  compute_timing(p);
  for (int k = 0; k < num_s_; ++k) {
    p.fail[k] = Fail::NONE;
  }
  for (int k = k0; k < num_s_; ++k) {
    if (!stands(p, query(p, k, p.air[k], p.far_side[k]), b_guess_at(p, k))) {
      p.fail[k] = Fail::STATIC;
    }
  }
  return p;
}

bool Planner::range_tilt(const Plan &p, const IndexRange &range, double max_tilt, Vec2d &out,
                         double &out_beyond) const {
  out_beyond = -1.0;
  auto stands = [&](const Vec2d &d) { return stands_over(p, range, d); };
  // Within the limit: rings of the base's inclination, least first, and of a ring's tilts that keep
  // a pose there, the middle of the widest arc of them (least_inclination_at): the one furthest
  // from failing.
  if (pick_least_tilt(TiltPick::RING, kTiltGridDeg, max_tilt, stands, out)) {
    return true;
  }
  // Beyond it, to twice the limit, just to say how much it would need: first along the axes and the
  // diagonals every 0.5 deg (cheap: a tilt that keeps a pose there bounds the need), then the whole
  // of every ring of the grid between the limit and that bound, least first -- the least ring with
  // a tilt that keeps a pose, and its first such tilt.
  const int from = floor_to_int(max_tilt / kTiltGridDeg + 1e-9) + 1;
  const int to = ceil_to_int(2.0 * max_tilt / kTiltGridDeg - 1e-9);
  int bound = kNone;
  for (int nt = from; nt <= to && bound == kNone; ++nt) {
    const double t = nt * kTiltGridDeg;
    if (abs(t / 0.5 - round(t / 0.5)) > 1e-6 && nt != to) {
      continue;
    }
    const Vec2d diag = tilt_at_inclination(Vec2d(1.0, 1.0), t);
    for (const Vec2d &d :
         {Vec2d(t, 0), Vec2d(-t, 0), Vec2d(0, t), Vec2d(0, -t), diag, Vec2d(-diag.x(), diag.y()),
          Vec2d(diag.x(), -diag.y()), Vec2d(-diag.x(), -diag.y())}) {
      if (stands(d)) {
        bound = nt;
        break;
      }
    }
  }
  for (int nt = from; bound != kNone && nt <= bound; ++nt) {
    const double t = nt * kTiltGridDeg;
    for (const Vec2d &d : tilt_candidates(t, kTiltGridDeg)) {
      if (stands(d)) {
        out = d;
        out_beyond = t;
        return false;
      }
    }
  }
  return false;
}

bool Planner::stands_over(const Plan &p, const IndexRange &range, const Vec2d &tilt) const {
  for (int k = range.first; k <= range.last;
       k += (k + kSearchEvery <= range.last ? kSearchEvery : 1)) {
    InstantQuery q = query(p, k, p.air[k], p.far_side[k]);
    q.pitch_deg = tilt.x();
    q.roll_deg = tilt.y();
    if (!stands(p, q, b_guess_at(p, k))) {
      return false;
    }
  }
  return true;
}

bool Planner::least_tilt(const Plan &base, std::vector<IndexRange> &ranges,
                         std::vector<Vec2d> &tilts, std::vector<std::uint8_t> &has_tilt,
                         double &out_need, std::string &out_why, Plan *out_floor) const {
  const double max_tilt = max(0.0, static_cast<double>(t_.max_planned_tilt_deg));
  out_need = 0.0;
  ranges.clear();
  tilts.clear();
  has_tilt.clear();
  Plan p = at_floor(base);
  // And where the plan at its own speeds found no pose standing: at the floor another set may be
  // off the ground there and stand level, but the tilted plan runs at the plan's speeds. Such a
  // sample is a failure of the tilt's stretches too, searched with the floor's sets: standing level
  // there at the floor, it takes the least tilt on the grid -- which is what a corridor just under
  // min_corridor_cm at speed needs (0.25-0.5 deg buys most of a centimetre of corridor; the plan
  // verifies it at its speeds). Searched with the sets the plan at its speeds has off the ground
  // (which the tilted plan, re-timed, need not keep), or only widening the floor's stretches, the
  // planner refuses crossings this way plans (Curb.TiltAtSpeedSamples 1 and 2, kept for
  // comparison).
  const int mode = tilt_at_speed_mode();
  std::vector<int> at_speed;
  for (int k = index(level_from_s_); k < num_s_; ++k) {
    if (p.fail[k] == Fail::NONE && has(base.fail, k) && base.fail[k] == Fail::STATIC) {
      at_speed.push_back(k);
      if (mode == 2) {
        continue;
      }
      p.fail[k] = Fail::STATIC;
      if (mode == 1) {
        p.air[k] = base.air[k];
        p.far_side[k] = base.far_side[k];
        if (has(p.touch, k) && has(base.touch, k)) {
          p.touch[k] = base.touch[k];
        }
        if (has(p.carry, k) && has(base.carry, k)) {
          p.carry[k] = base.carry[k];
        }
      }
    }
  }
  ranges = fail_ranges(p);
  if (mode == 2) {
    const int merge = round_to_int(kMergeFailCm / ds_);
    for (const int k : at_speed) {
      for (int r = 0; r < count(ranges); ++r) {
        IndexRange &span = ranges[r];
        const int lo = min(span.first, k), hi = max(span.last, k);
        const bool near_side = k >= span.first - merge && k <= span.last + merge;
        const bool apart = (r == 0 || lo - ranges[r - 1].last > merge) &&
                           (r + 1 == count(ranges) || ranges[r + 1].first - hi > merge);
        if (near_side && apart) {
          span = IndexRange(lo, hi);
          break;
        }
      }
    }
  }
  if (count(ranges) == 0) {
    out_why = "nothing to tilt for";
    return false;
  }
  std::vector<double> beyond;
  auto search = [&](int r) {
    Vec2d found = Vec2d{};
    double b = -1.0;
    const bool ok = range_tilt(p, ranges[r], max_tilt, found, b);
    tilts[r] = found;
    has_tilt[r] = ok ? 1 : 0;
    beyond[r] = b;
  };
  tilts.resize(count(ranges));
  has_tilt.resize(count(ranges));
  beyond.resize(count(ranges));
  for (int r = 0; r < count(ranges); ++r) {
    search(r);
  }
  bool all = true;
  for (int r = 0; r < count(ranges); ++r) {
    const double size = has_tilt[r] ? inclination_deg(tilts[r].x(), tilts[r].y()) : beyond[r];
    out_need = max(out_need, size < 0.0 ? std::numeric_limits<double>::max() : size);
    if (has_tilt[r]) {
      continue;
    }
    if (all) {
      out_why =
          beyond[r] > 0.0
              ? text("at %.0f..%.0f cm the least tilt that keeps a pose inclines the base %.2f deg "
                     "(%+.2f pitch, %+.2f roll) > MaxPlannedTiltDeg %.2f (the inclination)",
                     s_at(ranges[r].first), s_at(ranges[r].last), beyond[r], tilts[r].x(),
                     tilts[r].y(), max_tilt)
              : text("at %.0f..%.0f cm no tilt keeps a pose within MaxPlannedTiltDeg %.2f, nor any "
                     "along the axes or the diagonals up to %.1f deg",
                     s_at(ranges[r].first), s_at(ranges[r].last), max_tilt, 2.0 * max_tilt);
    }
    all = false;
    if (plan_debug()) {
      const double t = floor(max_tilt / kTiltGridDeg) * kTiltGridDeg;
      for (const Vec2d &d : {Vec2d(t, 0), Vec2d(-t, 0), Vec2d(0, t), Vec2d(0, -t)}) {
        std::string line = text("dbg tilt (%s) %+.2f/%+.2f over %.0f..%.0f fails at", base.name,
                                d.x(), d.y(), s_at(ranges[r].first), s_at(ranges[r].last));
        int count = 0;
        for (int k = ranges[r].first; k <= ranges[r].last; ++k) {
          InstantQuery q = query(p, k, p.air[k], p.far_side[k]);
          q.pitch_deg = d.x();
          q.roll_deg = d.y();
          InstantResult span;
          if (!feasible(q, b_guess_at(p, k), &span) && count++ < 12) {
            line += text(" %.0f[%02x %+.1f..%+.1f L%d H%d m%.1f%s]", s_at(k), p.air[k],
                         span.lo - b0_, span.hi - b0_, span.lo_leg, span.hi_leg, span.margin,
                         span.reach ? "" : " noreach");
          }
        }
        tried_.push_back(line + text(" (%d)", count));
      }
    }
  }
  if (out_floor) {
    *out_floor = std::move(p);
  }
  return all;
}

bool Planner::tilt_plan(const Plan &base, std::span<const IndexRange> ranges,
                        std::span<const Vec2d> tilts, std::span<const int> stops_at, Plan &out,
                        std::string &out_why, bool placements,
                        std::vector<int> *out_failing) const {
  // Tilt over those stretches (and stop at stops_at) and plan again. An easing with too little time
  // slows the robot over it (the cap kept from one attempt to the next); a ramp whose own poses
  // fail widens the hold. Where an easing between two stretches has too little time even at the
  // floor speed it runs into them: centred on the gap, then into the earlier stretch only, then
  // into the later only, then -- the smaller stretch's tilt left out -- straight on; the first that
  // verifies.
  ++count_tilt_plans_;
  Plan p = base;
  std::string tight;
  auto run = [&](std::vector<IndexRange> hold, std::span<const Vec2d> tilts_v, std::uint8_t mode,
                 Plan &last, std::vector<int> &out_tight_pairs) {
    std::vector<double> tilt_cap;
    tilt_cap.assign(num_s_, kNoCap);
    std::vector<std::uint8_t> modes;
    modes.assign(count(hold) + 1, mode);
    out_tight_pairs.clear();
    int slow_rounds = 0;
    for (int attempt = 0; attempt < (mode == 0 ? 4 : 3) + (slow_tilt_ ? kMaxSlowTiltRounds : 0);
         ++attempt) {
      Plan q = base;
      for (int k = 0; k < num_s_; ++k) {
        q.fail[k] = Fail::NONE;
        q.v_cap[k] = free_cap(k);
        q.stop[k] = 0;
      }
      q.tilt_cap = tilt_cap;
      for (const int s : stops_at) {
        q.stop[clamp(s, 0, num_s_ - 1)] = 1;
      }
      q.stops = count(stops_at);
      apply_level_in_cap(q);
      // The easings timed on the base plan's speeds, then on the tilted
      // plan's own (twice: the speeds move with the tilt).
      apply_tilt(q, hold, tilts_v, nullptr, modes);
      evaluate(q, false);
      apply_tilt(q, hold, tilts_v, nullptr, modes);
      evaluate(q, false);
      if (!is_ok(q)) {
        Plan qs = q;
        evaluate(qs, true);
        if (is_ok(qs) || qs.count_fails() < q.count_fails()) {
          q = qs;
        }
      }
      // The easings once more, on the speeds this plan keeps: the
      // S-curve holds in time as the robot will drive it.
      std::vector<TiltGap> gaps;
      apply_tilt(q, hold, tilts_v, &gaps, modes);
      for (int k = 0; k < num_s_; ++k) {
        if (q.fail[k] == Fail::HEIGHT || q.fail[k] == Fail::VERIFY) {
          q.fail[k] = Fail::NONE;
        }
      }
      q.height_ok = height_path(q);
      verify_plan(q);
      q.first_fail = first_fail_of(q);
      last = q;
      if (is_ok(q)) {
        // Gentler easings where the plan's own speeds give them the time (kGentleTiltShare of
        // tilt_rate_deg_per_sec): the same plan, its base turning slower, kept where it verifies so
        // -- the limit is a bound, and a plan easing at it leaves nothing for the legs' lag and the
        // landings' jolts.
        if (gentle_tilt_on()) {
          Plan g = q;
          std::vector<TiltGap> gentle_gaps;
          if (apply_tilt(g, hold, tilts_v, &gentle_gaps, modes, kGentleTiltShare) &&
              count(gentle_gaps) == 0) {
            for (int k = 0; k < num_s_; ++k) {
              g.fail[k] =
                  g.fail[k] == Fail::HEIGHT || g.fail[k] == Fail::VERIFY ? Fail::NONE : g.fail[k];
            }
            g.height_ok = height_path(g);
            verify_plan(g);
            g.first_fail = first_fail_of(g);
            if (is_ok(g)) {
              last = g;
            }
          }
        }
        return true;
      }
      bool changed = false;
      // Easings with too little time between their stretches: slower over them, where a speed at or
      // above the floor gives them the time (the stretches then held whole).
      for (const TiltGap &g : gaps) {
        if (g.cap_cm_s < floor_ - 1e-6) {
          add_unique(out_tight_pairs, g.hold);
          tight = text("the tilt cannot be eased from one stretch to the next between %.0f and "
                       "%.0f cm (%.2f s) at the floor speed, and the stretches do not stand with "
                       "the easing run into them",
                       s_at(g.first), s_at(g.last), g.need_seconds);
          continue;
        }
        // (Never under the floor for a gap the floor gives the time: 3% in
        // hand, but not below it.)
        const double cap = max(floor_, 0.97 * g.cap_cm_s);
        for (int k = max(0, g.first); k <= min(num_s_ - 1, g.last); ++k) {
          if (tilt_cap[k] > cap + 1e-6) {
            tilt_cap[k] = cap;
            changed = true;
          }
        }
      }
      if (!changed) {
        // Ramps whose poses fail: hold the tilt over them.
        for (int k = 0; k < num_s_; ++k) {
          if (q.fail[k] == Fail::NONE) {
            continue;
          }
          for (int r = 0; r < count(hold); ++r) {
            // Widened within 40 cm, never into the next stretch's hold.
            const int reach = round_to_int(40.0 / ds_);
            const int lowest = r > 0 ? hold[r - 1].last + 1 : 0;
            const int highest = r + 1 < count(hold) ? hold[r + 1].first - 1 : num_s_ - 1;
            if (k >= max(lowest, hold[r].first - reach) && k < hold[r].first) {
              hold[r].first = k;
              changed = true;
            } else if (k > hold[r].last && k <= min(highest, hold[r].last + reach)) {
              hold[r].last = k;
              changed = true;
            }
          }
        }
      }
      if (!changed && slow_tilt_ && slow_rounds < kMaxSlowTiltRounds && slow_attempts_left_ > 0) {
        --slow_attempts_left_;
        // Samples that fail at the plan's speeds but stand still (the least tilt is taken where
        // they stand at the floor): slower over them, never under the floor -- a tilt is not made
        // larger for want of time the robot can take by slowing.
        ++slow_rounds;
        const int pad = round_to_int(kSlowTiltPadCm / ds_);
        for (int k = index(level_from_s_); k < num_s_; ++k) {
          if (q.fail[k] == Fail::NONE || q.fail[k] == Fail::STATIC) {
            continue;
          }
          for (int j = max(0, k - pad); j <= min(num_s_ - 1, k + pad); ++j) {
            const double want = max(floor_, kSlowTiltShare * max(q.v[j], floor_));
            if (tilt_cap[j] > want + 1e-6 && q.v[j] > floor_ + 1e-6) {
              tilt_cap[j] = want;
              changed = true;
            }
          }
        }
      }
      if (!changed || stopped() || over_slow_work()) {
        break;
      }
    }
    return false;
  };
  if (stopped()) {
    // (Another grid's plan is kept: no attempt made.)
    out_why = kGridStoppedPrefix + stopped_why_;
    if (out_failing) {
      out_failing->clear();
    }
    return false;
  }
  std::vector<int> tight_pairs;
  Plan last;
  const std::vector<IndexRange> holds(ranges.begin(), ranges.end());
  if (run(holds, tilts, 0, last, tight_pairs)) {
    out = last;
    return true;
  }
  p = last;
  if (out_failing) {
    // The stretches the failure is about: each failing sample's nearest (both of two it lies
    // between). (Not the two an easing between found too little time: a larger tilt only asks more
    // time of it.)
    out_failing->clear();
    for (int k = index(level_from_s_); k < num_s_; ++k) {
      if (last.fail[k] == Fail::NONE) {
        continue;
      }
      int nearest = kNone;
      int best = std::numeric_limits<int>::max();
      for (int r = 0; r < count(holds); ++r) {
        const int gap =
            k < holds[r].first ? holds[r].first - k : (k > holds[r].last ? k - holds[r].last : 0);
        if (gap < best) {
          best = gap;
          nearest = r;
        }
        if (r + 1 < count(holds) && k > holds[r].last && k < holds[r + 1].first) {
          add_unique(*out_failing, r);
          add_unique(*out_failing, r + 1);
        }
      }
      if (nearest != kNone) {
        add_unique(*out_failing, nearest);
      }
    }
    std::sort(out_failing->begin(), out_failing->end());
  }
  if (placements && count(tight_pairs) > 0) {
    // Too little time even at the floor: into the earlier stretch only,
    // into the later only, then without the smaller stretch of each pair.
    for (const std::uint8_t mode : {std::uint8_t(1), std::uint8_t(2)}) {
      std::vector<int> ignored;
      if (run(holds, tilts, mode, last, ignored)) {
        out = last;
        return true;
      }
    }
    std::vector<IndexRange> fewer;
    std::vector<Vec2d> fewer_tilts;
    std::set<int> drop;
    for (const int g : tight_pairs) {
      // The easing out of hold g into hold g + 1.
      if (g >= 0 && g + 1 < count(holds)) {
        const Vec2d a = tilts[g], b = tilts[g + 1];
        drop.insert(inclination_deg(a.x(), a.y()) < inclination_deg(b.x(), b.y()) ? g : g + 1);
      }
    }
    for (int r = 0; r < count(holds); ++r) {
      if (!drop.contains(r)) {
        fewer.push_back(holds[r]);
        fewer_tilts.push_back(tilts[r]);
      }
    }
    std::vector<int> ignored;
    if (count(drop) > 0 && count(fewer) > 0 && run(fewer, fewer_tilts, 0, last, ignored)) {
      out = last;
      return true;
    }
  }
  if (plan_debug_attempts()) {
    for (int k = max(0, index(level_from_s_) - 1); k < num_s_; ++k) {
      tried_.push_back(
          text("dbgtilt (%s) %5.0f v %7.3f cap %5.1f by %d air %02x/%02x far %02x fail %d corr "
               "%+6.1f..%+6.1f b %+6.1f x %+5.1f/%+5.1f m %6.2f tilt %+.5f/%+.5f%s",
               base.name, s_at(k), p.v[k], p.v_cap[k], p.cap_by[k], p.air[k], p.static_air[k],
               p.far_side[k], static_cast<int>(p.fail[k]), p.b_lo[k] - b0_, p.b_hi[k] - b0_,
               p.b[k] - b0_, p.x[0][k], p.x[1][k], p.margin[k], p.pitch[k], p.roll[k],
               p.stop[k] ? " STOP" : ""));
    }
  }
  // The most inclined of the stretches' tilts, by its inclination.
  Vec2d most = Vec2d{};
  for (const Vec2d &tlt : tilts) {
    most = inclination_deg(tlt.x(), tlt.y()) > inclination_deg(most.x(), most.y()) ? tlt : most;
  }
  out_why =
      text("tilting %.2f deg (%+.2f pitch, %+.2f roll) where level fails, the plan still does not "
           "verify: %s",
           inclination_deg(most.x(), most.y()), most.x(), most.y(), describe_fail(p, p.first_fail));
  if (!tight.empty()) {
    out_why += "; " + tight;
  }
  return false;
}

bool Planner::try_tilt(std::span<const Plan *const> bases, Plan &out, std::string &out_why) const {
  // The least tilt over the candidate plans (each its own centre-wheel paths: where the centre
  // wheels cross moves where the chassis is when they do), each stretch's least by both picks, then
  // planned, least inclined first (search_tilts).
  const double started = clock_seconds();
  const double limit = max(0.0, static_cast<double>(t_.max_planned_tilt_deg));
  const double max_tilt = tilt_ceiling_deg_ >= 0.0 ? min(limit, tilt_ceiling_deg_) : limit;
  const OnExit at_end3([&] { time_tilt_ += clock_seconds() - started; });
  // (This search's own note: a plan found without one does not carry an
  // earlier search's.)
  tilt_note_.clear();
  if (max_tilt < kTiltGridDeg) {
    out_why = "no planned tilt is allowed (MaxPlannedTiltDeg 0)";
    return false;
  }
  const int picks = tilt_picks_mode();
  auto size_of = [](std::span<const Vec2d> tilts) {
    double most = 0.0;
    for (const Vec2d &tlt : tilts) {
      most = max(most, inclination_deg(tlt.x(), tlt.y()));
    }
    return most;
  };
  auto describe = [&](const BaseTilt &c, std::span<const Vec2d> tilts) {
    std::string stretches;
    for (int r = 0; r < count(c.ranges) && r < count(tilts); ++r) {
      stretches += text("%s%.0f..%.0f cm %+.2f/%+.2f", r ? ", " : "", s_at(c.ranges[r].first),
                        s_at(c.ranges[r].last), tilts[r].x(), tilts[r].y());
    }
    return text("%.2f deg over %d stretch%s (%s)", size_of(tilts), count(c.ranges),
                count(c.ranges) == 1 ? "" : "es", stretches);
  };
  // The candidates' least tilts: as a search up to the same limit found
  // them, or searched now (and kept, searched up to the limit).
  const bool at_limit = max_tilt >= limit - 1e-9;
  const bool cached = tilt_bases_kept_ && count(tilt_bases_at_limit_) == count(bases);
  std::vector<BaseTilt> found;
  if (cached) {
    found = tilt_bases_at_limit_;
    tried_.push_back(
        "tilt: the candidates' least tilts as the search up to the same limit found them");
    // Under a lower ceiling (a slowed search for less tilt): the rings' least tilts where they are
    // within it -- a ring's least is the least, searched up from none -- and none where they are
    // not. Not so the squares: their search takes, size by size, the first pose that stands within
    // its ceiling, so one over this ceiling may hide a less inclined one at a larger size -- those
    // stretches are searched again under it.
    for (BaseTilt &c : found) {
      if (at_limit) {
        break;
      }
      if (c.has_ring && size_of(c.ring) > max_tilt + 1e-9) {
        c.has_ring = false;
        c.need = min(c.need, size_of(c.ring));
        c.why = text("its least tilt %.2f deg is over %.2f", size_of(c.ring), max_tilt);
      }
      if (c.has_square && size_of(c.square) > max_tilt + 1e-9) {
        for (int r = 0; r < count(c.ranges) && c.has_square; ++r) {
          if (inclination_deg(c.square[r].x(), c.square[r].y()) > max_tilt + 1e-9) {
            c.has_square = pick_least_tilt(
                TiltPick::SQUARE, kTiltGridDeg, max_tilt,
                [&](const Vec2d &d) { return stands_over(c.floor, c.ranges[r], d); }, c.square[r]);
          }
        }
      }
      c.least = std::numeric_limits<double>::max();
      if (c.has_ring) {
        c.least = size_of(c.ring);
      }
      if (c.has_square) {
        c.least = min(c.least, size_of(c.square));
      }
    }
  }
  const double least_started = clock_seconds();
  // One candidate's least tilts, by the planner Pl (this one, or a fork).
  auto least_for = [&](const Planner &pl, const Plan *b, BaseTilt &c) {
    c.base = b;
    c.has_ring = pl.least_tilt(*b, c.ranges, c.ring, c.has, c.need, c.why, &c.floor);
    if (picks != 1 && c.has_ring && count(c.ranges) > 0) {
      // The square's least of each stretch, on the same plan -- only where the rings found one for
      // every stretch within the limit (the squares sample the same tilts no finer; searched where
      // the rings found none they cost the most and find the least).
      c.has_square = true;
      c.square.resize(count(c.ranges));
      for (int r = 0; r < count(c.ranges) && c.has_square; ++r) {
        c.has_square = pick_least_tilt(
            TiltPick::SQUARE, kTiltGridDeg, max_tilt,
            [&](const Vec2d &d) { return pl.stands_over(c.floor, c.ranges[r], d); }, c.square[r]);
      }
    }
    c.has_ring = c.has_ring && picks != 2;
    if (c.has_ring) {
      c.least = size_of(c.ring);
    }
    if (c.has_square) {
      c.least = min(c.least, size_of(c.square));
    }
    std::string line = c.has_ring ? describe(c, c.ring) : c.why;
    if (c.has_square) {
      line += "; per axis " + describe(c, c.square);
    }
    pl.tried_.push_back(text("tilt for %s: %s", b->name, line));
  };
  // (Curb.PlanForks: forks_now() of them at once, each on a fork,
  // joined in the candidates' order.)
  const int forks = forks_now();
  for (int b0 = 0; b0 < count(bases) && !cached; b0 += forks) {
    if (stopped()) {
      return false;
    }
    const int num = min(forks, count(bases) - b0);
    if (num == 1) {
      least_for(*this, bases[b0], found.emplace_back());
      continue;
    }
    std::vector<std::unique_ptr<Planner>> fs;
    std::vector<BaseTilt> cs;
    cs.resize(num);
    for (int i = 0; i < num; ++i) {
      fs.push_back(fork());
    }
    parallel_for(num, [&](int i) { least_for(*fs[i], bases[b0 + i], cs[i]); });
    for (int i = 0; i < num; ++i) {
      join(*fs[i], true);
      found.push_back(std::move(cs[i]));
    }
  }
  time_least_tilts_ += clock_seconds() - least_started;
  std::stable_sort(found.begin(), found.end(), [](const BaseTilt &a, const BaseTilt &b) {
    const bool has_a = a.has_ring || a.has_square, has_b = b.has_ring || b.has_square;
    const double la = tilt_step(a.least, kTiltOrderDeg), lb = tilt_step(b.least, kTiltOrderDeg);
    return has_a != has_b ? has_a : (has_a ? la < lb - 1e-9 : a.need < b.need);
  });
  if (at_limit && !cached) {
    tilt_bases_at_limit_ = found;
    tilt_bases_kept_ = true;
  }
  if (count(found) == 0) {
    out_why = "nothing to tilt for";
    return false;
  }
  // The few candidate plans whose least tilts are least (a plan costs tens
  // to hundreds of milliseconds), each by both picks.
  std::vector<TiltSearchCandidate> cands;
  int first_of[2] = {kNone, kNone};
  for (int b = 0; b < count(found) && b < kMaxFallbackCandidates; ++b) {
    const BaseTilt &c = found[b];
    for (const TiltPick pick : {TiltPick::RING, TiltPick::SQUARE}) {
      if (pick == TiltPick::RING ? c.has_ring : c.has_square) {
        int &first = first_of[pick == TiltPick::RING ? 0 : 1];
        first = first == kNone ? count(cands) : first;
        cands.push_back({b, pick, pick == TiltPick::RING ? c.ring : c.square});
      }
    }
  }
  // What tilting more would need: the least of the candidate plans whose
  // least tilt is over the limit.
  double beyond = -1.0;
  for (const BaseTilt &c : found) {
    if (!c.has_ring && !c.has_square && c.need > max_tilt &&
        c.need < std::numeric_limits<double>::max()) {
      beyond = beyond < 0.0 ? c.need : min(beyond, c.need);
    }
  }
  std::string why = found[0].why;
  bool first_plan = true;
  auto pick_name = [](const TiltSearchCandidate &c) {
    return c.pick == TiltPick::SQUARE ? ", per axis" : "";
  };
  auto how_of = [](const TiltTry &Try, TiltPick pick) {
    return Try.way == 0
               ? (pick == TiltPick::SQUARE ? "the least larger axis" : "the least inclination")
               : (pick == TiltPick::SQUARE ? "its direction, per axis" : "its direction");
  };
  // One tilted plan, by the planner Pl (this one, or a fork); and those made ahead on forks
  // (Curb.PlanForks), each taken as the search comes to it -- its work and lines then -- or, never
  // come to, only its memos.
  auto plan_on = [&](const Planner &pl, const TiltTry &Try, Plan &out_plan,
                     std::string &out_plan_why, std::vector<int> &out_failing) {
    const TiltSearchCandidate &sc = cands[Try.candidate];
    const BaseTilt &c = found[sc.base];
    // (The other placements of a tight easing on each pick's first
    // candidate's least tilt only: each placement is a plan.)
    const bool placements =
        Try.more <= 0.0 && Try.candidate == first_of[sc.pick == TiltPick::RING ? 0 : 1];
    return pl.tilt_plan(*c.base, c.ranges, Try.tilts, {}, out_plan, out_plan_why, placements,
                        &out_failing);
  };
  struct Ahead {
    TiltTry Try;
    bool ok = false;
    bool taken = false;
    std::vector<int> failing;
    Plan plan;
    std::string why;
    std::unique_ptr<Planner> f;
  };
  std::vector<Ahead> aheads;
  auto same_try = [](const TiltTry &a, const TiltTry &b) {
    return a.candidate == b.candidate && a.more == b.more && a.way == b.way && a.tilts == b.tilts;
  };
  auto prefetch = [&](std::span<const TiltTry> tries) {
    std::vector<int> todo;
    for (int t = 0; t < count(tries); ++t) {
      if (!any_of(aheads, [&](const Ahead &a) { return same_try(a.Try, tries[t]); })) {
        todo.push_back(t);
      }
    }
    // (One alone is made here as it is asked for.)
    if (count(todo) < 2 || stopped()) {
      return;
    }
    const int first = count(aheads);
    for (const int t : todo) {
      Ahead &a = aheads.emplace_back();
      a.Try = tries[t];
      a.f = fork();
    }
    parallel_for(count(todo), [&](int i) {
      Ahead &a = aheads[first + i];
      a.ok = plan_on(*a.f, a.Try, a.plan, a.why, a.failing);
    });
    for (int i = first; i < count(aheads); ++i) {
      join(*aheads[i].f, false);
    }
  };
  auto larger = [&](const TiltTry &Try, const BaseTilt &c) {
    std::string which, dirs;
    for (const int r : Try.larger) {
      which += text("%s%.0f..%.0f cm", which.empty() ? "" : ", ", s_at(c.ranges[r].first),
                    s_at(c.ranges[r].last));
      dirs += text("%s%+.2f/%+.2f", dirs.empty() ? "" : ", ", Try.tilts[r].x(), Try.tilts[r].y());
    }
    return text("%.2f deg larger at %s (%s, %s)", Try.more, which, dirs,
                how_of(Try, cands[Try.candidate].pick));
  };
  const double plans_started = clock_seconds();
  const OnExit at_end4([&] { time_tilt_plans_ += clock_seconds() - plans_started; });
  const TiltSearchResult r = search_tilts(
      cands, max_tilt, kTiltGridDeg, kTiltEscalationDeg,
      // (Slowed for a tilt less than one found, a few larger tries; slowed
      // where none was found, the candidates' least tilts only.)
      slow_tilt_ ? (tilt_ceiling_deg_ >= 0.0 ? min(max_tilt_plans(), kSlowTiltLargerTries)
                                             : kSlowTiltWhenNoneLargerTries)
                 : max_tilt_plans(),
      [&](int cand, int stretch, const Vec2d &d) {
        const BaseTilt &c = found[cands[cand].base];
        return has(c.ranges, stretch) && stands_over(c.floor, c.ranges[stretch], d);
      },
      [&](const TiltTry &Try, std::vector<int> &out_failing) {
        if (stopped() || over_slow_work()) {
          // (No failing stretches: the search runs out at once.)
          return false;
        }
        const TiltSearchCandidate &sc = cands[Try.candidate];
        const BaseTilt &c = found[sc.base];
        std::string plan_why;
        bool ok = false;
        if (const int at =
                index_of(aheads, [&](const Ahead &x) { return !x.taken && same_try(x.Try, Try); });
            at != kNone) {
          Ahead *const a = &aheads[at];
          a->taken = true;
          join(*a->f, true);
          ok = a->ok;
          out_failing = a->failing;
          plan_why = a->why;
          if (ok) {
            out = std::move(a->plan);
          }
        } else {
          ok = plan_on(*this, Try, out, plan_why, out_failing);
        }
        if (ok) {
          tried_.push_back(text("tilt for %s%s: planned %s", c.base->name, pick_name(sc),
                                Try.more > 0.0 ? larger(Try, c) : describe(c, Try.tilts)));
          return true;
        }
        tried_.push_back(Try.more > 0.0
                             ? text("tilt for %s%s, %s: %s", c.base->name, pick_name(sc),
                                    larger(Try, c), plan_why)
                             : text("tilt for %s%s: %s", c.base->name, pick_name(sc), plan_why));
        if (first_plan) {
          why = plan_why;
          first_plan = false;
        }
        return false;
      },
      forks_now(), prefetch);
  tried_.push_back(text("tilt search: %d tilted plan%s (%d with stretches made larger)%s", r.plans,
                        r.plans == 1 ? "" : "s", r.larger_plans,
                        r.capped ? ", larger ones past Curb.MaxTiltPlans untried" : ""));
  if (r.found) {
    const TiltSearchCandidate &sc = cands[r.planned.candidate];
    const BaseTilt &c = found[sc.base];
    if (r.planned.more > 0.0) {
      tilt_note_ =
          text("the least tilt (%.2f deg) did not verify at the plan's speeds: %s; %d tilted plans",
               size_of(sc.tilts), larger(r.planned, c), r.plans);
    } else if (r.plans > 1 || sc.pick == TiltPick::SQUARE) {
      tilt_note_ =
          text("the least tilt%s; %d tilted plan%s", sc.pick == TiltPick::SQUARE ? " per axis" : "",
               r.plans, r.plans == 1 ? "" : "s");
    }
    return true;
  }
  // What would cure it, named: a tilt over max_planned_tilt_deg that was not tried (a larger one of
  // a stretch, or another candidate's least), and a search cut short.
  const double over =
      r.cut_deg < 0.0 ? beyond : (beyond < 0.0 ? r.cut_deg : min(r.cut_deg, beyond));
  if (over > 0.0 && !first_plan) {
    why += text("; tilts inclining the base more than MaxPlannedTiltDeg %.2f were not tried (the "
                "least of them %.2f deg)",
                max_tilt, over);
  }
  if (r.capped) {
    why += text("; the tilt search made %d tilted plans and left the more inclined larger tries "
                "untried (Curb.MaxTiltPlans)",
                r.plans);
  }
  out_why = why;
  return false;
}

bool Planner::try_mixed(std::span<const Plan *const> bases, Plan &out, std::string &out_why) const {
  // Stretch by stretch: the least tilt where one up to max_planned_tilt_deg keeps a pose, a level
  // planned stop at the start of each stretch where none does (or, where every stretch has one, at
  // the one that needs the most) -- over the candidates that stand still most.
  const double started = clock_seconds();
  const OnExit at_end5([&] { time_tilt_ += clock_seconds() - started; });
  if (t_.max_planned_tilt_deg < kTiltGridDeg) {
    out_why = "no planned tilt is allowed (MaxPlannedTiltDeg 0)";
    return false;
  }
  std::vector<const Plan *> order(bases.begin(), bases.end());
  std::stable_sort(order.begin(), order.end(), [](const Plan *a, const Plan *b) {
    return a->count_static() < b->count_static();
  });
  out_why = "no stretch has a tilt within MaxPlannedTiltDeg where another needs a stop";
  const double max_tilt = max(0.0, static_cast<double>(t_.max_planned_tilt_deg));
  bool first = true;
  for (int c = 0; c < min(kMaxFallbackCandidates, count(order)) && !stopped(); ++c) {
    std::vector<IndexRange> ranges;
    std::vector<Vec2d> tilts;
    std::vector<std::uint8_t> has;
    double need = 0.0;
    std::string why;
    Plan at_floor_plan;
    if (least_tilt(*order[c], ranges, tilts, has, need, why, &at_floor_plan)) {
      // Every stretch has a tilt within the limit, yet the tilt fallback found no plan that
      // verifies: stop at the stretch that needs the most and tilt the others (what a tighter limit
      // would leave to a stop).
      if (count(ranges) < 2) {
        continue;
      }
      int most = 0;
      for (int r = 1; r < count(ranges); ++r) {
        most = inclination_deg(tilts[r].x(), tilts[r].y()) >
                       inclination_deg(tilts[most].x(), tilts[most].y())
                   ? r
                   : most;
      }
      has[most] = 0;
    }
    if (!contains(has, 1)) {
      continue;
    }
    // Each stretch that has a tilt: the less inclined of the ring's and the square's least (to
    // kTiltOrderDeg; alike, the ring's), then -- if that plan does not verify -- the other where
    // they differ.
    std::vector<Vec2d> other = tilts;
    if (tilt_picks_mode() != 1) {
      for (int r = 0; r < count(ranges); ++r) {
        Vec2d sq;
        if (!has[r] ||
            !pick_least_tilt(
                TiltPick::SQUARE, kTiltGridDeg, max_tilt,
                [&](const Vec2d &d) { return stands_over(at_floor_plan, ranges[r], d); }, sq)) {
          continue;
        }
        if (tilt_step(inclination_deg(sq.x(), sq.y()), kTiltOrderDeg) <
            tilt_step(inclination_deg(tilts[r].x(), tilts[r].y()), kTiltOrderDeg) - 1e-9) {
          other[r] = tilts[r];
          tilts[r] = sq;
        } else {
          other[r] = sq;
        }
      }
    }
    for (int way = 0; way < 2; ++way) {
      const std::vector<Vec2d> &use = way == 0 ? tilts : other;
      if (way == 1 && other == tilts) {
        break;
      }
      std::vector<IndexRange> tilt_ranges;
      std::vector<Vec2d> tilt_values;
      std::vector<int> stops_at;
      for (int r = 0; r < count(ranges); ++r) {
        if (has[r]) {
          tilt_ranges.push_back(ranges[r]);
          tilt_values.push_back(use[r]);
        } else {
          stops_at.push_back(max(index(level_from_s_), ranges[r].first - 2));
        }
      }
      if (count(stops_at) > kMaxStops) {
        break;
      }
      std::string plan_why;
      if (tilt_plan(*order[c], tilt_ranges, tilt_values, stops_at, out, plan_why,
                    c == 0 && way == 0)) {
        return true;
      }
      tried_.push_back(text("tilt and stops for %s%s: %s", order[c]->name,
                            way ? " (the other pick)" : "", plan_why));
      if (first) {
        out_why = plan_why;
        first = false;
      }
    }
  }
  return false;
}

bool Planner::try_stops_over(std::span<const Plan *const> bases, Plan &out,
                             std::string &out_why) const {
  // Over the candidates that stand standing still most, a few of them: a
  // stop mends speed, not a pose the robot has no matter how slow.
  std::vector<const Plan *> order(bases.begin(), bases.end());
  std::stable_sort(order.begin(), order.end(), [](const Plan *a, const Plan *b) {
    return a->count_static() < b->count_static();
  });
  std::string first;
  for (int c = 0; c < min(kMaxFallbackCandidates, count(order)) && !stopped(); ++c) {
    std::string why;
    if (try_stops(*order[c], out, why)) {
      return true;
    }
    tried_.push_back(text("stops for %s: %s", order[c]->name, why));
    if (c == 0) {
      first = why;
    }
  }
  out_why = first;
  return false;
}

bool Planner::try_stops(const Plan &base, Plan &out, std::string &out_why) const {
  // Level, stopping where it cannot roll: the robot comes to rest at the start of each stretch that
  // fails, the centre wheels re-pose standing still, and it goes on.
  std::vector<int> stops;
  for (const IndexRange &r : fail_ranges(base)) {
    stops.push_back(max(index(level_from_s_), r.first - 2));
  }
  Plan p;
  for (int attempt = 0; attempt <= kMaxStops && count(stops) <= kMaxStops; ++attempt) {
    p = base;
    for (int k = 0; k < num_s_; ++k) {
      p.pitch[k] = p.roll[k] = 0.0;
      p.stop[k] = 0;
      p.v_cap[k] = free_cap(k);
      p.tilt_cap[k] = kNoCap;
      p.fail[k] = Fail::NONE;
    }
    apply_level_in_cap(p);
    for (int s : stops) {
      p.stop[s] = 1;
    }
    p.stops = count(stops);
    // The candidate's own centre-wheel paths first, then searched again
    // about the stops.
    Plan ps = p;
    evaluate(p, false);
    if (!is_ok(p)) {
      evaluate(ps, true);
      if (is_ok(ps) || ps.fails_less_than(p)) {
        p = ps;
      }
    }
    if (is_ok(p)) {
      out = p;
      return true;
    }
    bool added = false;
    for (const IndexRange &r : fail_ranges(p)) {
      const int at = max(index(level_from_s_), r.first - 2);
      bool have = false;
      for (int s : stops) {
        have = have || abs(s - at) <= 2;
      }
      if (!have) {
        stops.push_back(at);
        added = true;
        break;
      }
    }
    if (!added) {
      break;
    }
  }
  // (More stretches fail than stops are planned: none was tried.)
  out_why = count(stops) > kMaxStops && count(p.fail) == 0
                ? text("%d stretches fail, more than the %d planned stops allowed", count(stops),
                       kMaxStops)
                : describe_fail(p, p.first_fail);
  return false;
}

std::string Planner::describe_fail(const Plan &p, int k) const {
  if (!has(p.fail, k)) {
    return p.fail_why;
  }
  const bool static_ = p.fail[k] == Fail::STATIC;
  const std::uint32_t air = static_ ? p.static_air[k] : p.air[k];
  const std::uint32_t far_side = static_ ? p.static_far[k] : p.far_side[k];
  const InstantQuery q = query(p, k, air, far_side);
  InstantResult r;
  feasible(q, b_guess_at(p, k), &r);
  std::string up;
  for (int i = 0; i < n_; ++i) {
    if ((air >> i) & 1u) {
      up += (up.empty() ? "" : ", ") + leg_name(i);
    }
  }
  if (up.empty()) {
    up = "no wheel";
  }
  const std::string where =
      text("%.0f cm on (%s off the ground%s)", s_at(k), up, static_ ? ", standing still" : "");
  // (A centre wheel carrying for its rear's lift is down for the gait.)
  InstantQuery sets;
  sets.airborne = air;
  if (!static_ && has(p.carry, k)) {
    carry_touching_centres(m_, sets, p.carry[k]);
  }
  if (is_forbidden_set(in_.model, sets.airborne, m_.is_climb())) {
    return text("%s: a set the gait never lifts together (a same-side corner and centre, both "
                "fronts and a centre, or a centre and both rears)",
                where);
  }
  auto bound = [&](int leg) {
    return leg == -1 ? std::string("the belly")
                     : (leg >= 0 ? text("leg '%s'", leg_name(leg)) : std::string("nothing"));
  };
  if (r.lo > r.hi) {
    return text("%s: %s needs the chassis at %.1f cm or more, but %s needs it at %.1f cm or less",
                where, bound(r.lo_leg), r.lo - b0_, bound(r.hi_leg), r.hi - b0_);
  }
  if (r.width() < t_.min_corridor_cm) {
    return text("%s: %s and %s leave the chassis a corridor of %.2f cm (%.1f at least)", where,
                bound(r.lo_leg), bound(r.hi_leg), r.width(), t_.min_corridor_cm);
  }
  if (r.margin < req_) {
    return text("%s: the robot stands at most %.2f cm inside its wheels (%.1f at least)", where,
                r.margin, req_);
  }
  const int by = has(p.cap_by, k) ? p.cap_by[k] : kNone;
  if (p.fail[k] == Fail::SLOW && (by == kCapLevelIn || by == kCapWalk || by == kCapTilt ||
                                  by == kCapSeat || by >= kCapAfterLevelIn)) {
    // Slowed under the floor by something other than parting wheels.
    const std::string what =
        by == kCapLevelIn ? std::string("the level-in from the drive stance")
        : by == kCapWalk  ? std::string("the centre wheels' walk (CenterShiftSpeed)")
        : by == kCapTilt
            ? std::string("easing the planned tilt (TiltRateDegPerSec, TiltAccelDegPerSec2)")
        : by == kCapSeat
            ? std::string("the seat's shift (ShiftSpeedCmS)")
            : text("the '%s' wheel's lift (%.2f s ahead of its window at %.1f cm), which may not "
                   "begin before the level-in ends at %.1f cm",
                   leg_name(by - kCapAfterLevelIn), p.wheels[by - kCapAfterLevelIn].t_lift,
                   p.wheels[by - kCapAfterLevelIn].s_clear, level_from_s_);
    return text("%s: %s holds the robot to %.1f cm/s, under the floor %.1f", where, what, p.v[k],
                floor_);
  }
  if (p.fail[k] == Fail::SLOW) {
    // Which of them are up only for the speed, and what parting each pair
    // would cost.
    std::string roles;
    const double s = s_at(k);
    for (int i = 0; i < n_; ++i) {
      if ((air >> i) & 1u) {
        const WheelPlan &w = p.wheels[i];
        roles += text(" %s %s [%.0f..%.0f, up %.0f..%.0f]", leg_name(i),
                      s < w.s_clear ? "lifting" : (s >= w.s_land ? "landing" : "crossing"),
                      w.s_clear, w.s_land, w.s_lift_start, w.s_loaded);
      }
    }
    std::string pairs;
    for (int i = 0; i < n_; ++i) {
      for (int j = 0; j < n_; ++j) {
        if (i == j || !((air >> i) & 1u) || !((air >> j) & 1u) ||
            p.wheels[i].s_land > p.wheels[j].s_clear) {
          continue;
        }
        const WheelPlan &wi = p.wheels[i];
        const WheelPlan &wj = p.wheels[j];
        const bool no_i =
            feasible(query(p, k, air & ~(1u << i), far_side | (s >= wi.s_land ? (1u << i) : 0u)),
                     b_guess_at(p, k));
        const bool no_j = feasible(query(p, k, air & ~(1u << j), far_side), b_guess_at(p, k));
        pairs += text(" %s->%s %.1f cm/s (%s/%s)", leg_name(i), leg_name(j),
                      (wj.s_clear - wi.s_land) /
                          max(1e-3, wi.t_plant + kLoadSeconds + wj.t_lift + kGapMarginSeconds),
                      no_i ? "ok" : "no", no_j ? "ok" : "no");
      }
    }
    if (roles.empty() && by >= 0 && by < n_) {
      // Slowed here for a stretch that reaches here: a lift's lead or a
      // landing's tail elsewhere.
      const WheelPlan &w = p.wheels[by];
      return text("%s: the '%s' wheel's lift lead (%.2f s to its window at %.1f cm) or landing "
                  "tail (%.2f s from %.1f cm), parted from wheels it may not be off the ground "
                  "with, holds the robot to %.1f cm/s, under the floor %.1f",
                  where, leg_name(by), w.t_lift, w.s_clear, w.t_plant + kLoadSeconds, w.s_land,
                  p.v[k], floor_);
    }
    if (roles.empty()) {
      return text(
          "%s: the speed is %.1f cm/s, under the floor %.1f (the ramps between the caps about it)",
          where, p.v[k], floor_);
    }
    return text("%s: the wheels' lifts and landings overlap unless the robot slows under the floor "
                "%.1f cm/s (v %.1f;%s;%s)",
                where, floor_, p.v[k], roles, pairs);
  }
  const std::string *at = find_in(p.why_at, k);
  return text("%s: %s", where, at ? *at : p.fail_why);
}

std::string Planner::floor_why(const Plan &p) const {
  const bool fore = count(p.v_no_fore) == num_s_;
  const std::vector<double> &v_ref = fore ? p.v_no_fore : p.v;
  if (count(v_ref) != num_s_ || count(p.cap_by) != num_s_ || count(p.v_cap) != num_s_) {
    return std::string();
  }
  const int k_rise = rise_end(p);
  const std::vector<std::uint8_t> at_stop = stop_runs(p);
  int k_min = kNone;
  for (int k = k_rise; k < num_s_; ++k) {
    if (!at_stop[k] && (k_min == kNone || v_ref[k] < v_ref[k_min])) {
      k_min = k;
    }
  }
  if (k_min == kNone || v_ref[k_min] >= cruise_ - 0.05) {
    return std::string();
  }
  int k_cap = kNone;
  for (int d = 0; d < num_s_ && k_cap == kNone; ++d) {
    for (const int j : {k_min - d, k_min + d}) {
      if (has(p.cap_by, j) && p.cap_by[j] != kNone && p.cap_by[j] != kCapFore &&
          p.v_cap[j] <= v_ref[k_min] + 0.5) {
        k_cap = j;
        break;
      }
    }
  }
  std::string why = "the ramps between the caps about it";
  if (k_cap != kNone) {
    const int by = p.cap_by[k_cap];
    why = by == kCapLevelIn ? std::string("the level-in")
          : by == kCapWalk  ? std::string("the centre wheels' walk (CenterShiftSpeed)")
          : by == kCapTilt
              ? std::string("easing the planned tilt (TiltRateDegPerSec, TiltAccelDegPerSec2)")
          : by == kCapSeat         ? std::string("the seat's shift (ShiftSpeedCmS)")
          : by >= kCapAfterLevelIn ? text("the '%s' wheel's lift lead, fitted after the level-in",
                                          leg_name(by - kCapAfterLevelIn))
                                   : text("the '%s' wheel's lift lead or landing tail, parted from "
                                          "wheels it may not be off the ground with",
                                          leg_name(by));
    why += text(" (capped at %.0f cm)", s_at(k_cap));
  }
  return text("floor %.1f cm/s at %.0f cm: %s", v_ref[k_min], s_at(k_min), why);
}

void Planner::output(const Plan &p, PlanClass plan_class, CurbSchedule &out) const {
  out.plan_class = plan_class;
  out.origin = in_.origin;
  out.heading = m_.get_heading();
  out.terrain = in_.terrain;
  out.wheels = p.wheels;
  out.sample_cm = ds_;
  out.level_from_s = level_from_s_;
  out.level_in_seconds = level_in_seconds_;
  out.level_in_latest_s = level_in_latest_;
  out.level_in_from_s = level_in_start_s(p);
  out.level_in_at_rest = level_in_at_rest_;
  out.level_in_at_once = level_in_at_once_;
  out.hold_speed_through_level_in = hold_through_level_in_;
  // This plan's own (the member holds the last plan verified's).
  measure_level_in(p);
  out.level_in_margin_cm = level_in_margin_cm_;
  out.approach_margin_cm = stance_margin_;
  out.samples.resize(num_s_);
  out.min_margin = std::numeric_limits<double>::max();
  out.narrowest_corridor_cm = std::numeric_limits<double>::max();
  out.planned_stops = 0;
  const int k0 = index(level_from_s_);
  double max_pitch = 0.0, max_roll = 0.0, max_incl = 0.0;
  out.tilt_range_cm = Vec2d{};
  bool tilted = false;
  for (int k = 0; k < num_s_; ++k) {
    ScheduleSample &s = out.samples[k];
    s.s = s_at(k);
    // Without the drive's slowing under the seat's forward shifts: the executor slows the base by
    // the seat's speed as it moves, not as planned (the seat follows the plan by travel, so a base
    // slowed on the plan's schedule slows the seat with it).
    s.v = has(p.v_no_fore, k) ? p.v_no_fore[k] : p.v[k];
    s.b = p.b[k];
    s.pitch_deg = p.pitch[k];
    s.roll_deg = p.roll[k];
    s.x[0] = p.x[0][k];
    s.x[1] = p.x[1][k];
    s.airborne_mask = p.air[k];
    s.margin = p.margin[k];
    s.seat_x = has(p.seat_x, k) ? p.seat_x[k] : in_.model.seat.zero_pivot.x();
    out.seat_planned = p.seat_planned;
    out.seat_end_x = p.seat_planned ? p.seat_end_x : s.seat_x;
    s.b_lo = p.b_lo[k];
    s.b_hi = p.b_hi[k];
    s.approach = k < k0;
    s.stop = p.stop[k] != 0;
    s.dwell_seconds = dwell_seconds(p, k);
    out.planned_stops += p.stop[k] != 0;
    if (k >= k0) {
      out.min_margin = min(out.min_margin, p.margin[k]);
      out.narrowest_corridor_cm = min(out.narrowest_corridor_cm, p.b_hi[k] - p.b_lo[k]);
    }
    max_pitch = abs(p.pitch[k]) > abs(max_pitch) ? p.pitch[k] : max_pitch;
    max_roll = abs(p.roll[k]) > abs(max_roll) ? p.roll[k] : max_roll;
    max_incl = max(max_incl, inclination_deg(p.pitch[k], p.roll[k]));
    if (abs(p.pitch[k]) > 1e-9 || abs(p.roll[k]) > 1e-9) {
      out.tilt_range_cm = tilted ? Vec2d(out.tilt_range_cm.x(), s.s) : Vec2d(s.s, s.s);
      tilted = true;
    }
  }
  out.min_margin = out.min_margin == std::numeric_limits<double>::max() ? 0.0 : out.min_margin;
  out.narrowest_corridor_cm = out.narrowest_corridor_cm == std::numeric_limits<double>::max()
                                  ? 0.0
                                  : out.narrowest_corridor_cm;
  out.planned_tilt_deg = Vec2d(max_pitch, max_roll);
  out.planned_max_tilt_deg = max_incl;
  out.v_floor = p.v_floor;
  out.centres_held = p.ground_held;
  out.centres_searched = p.searched_paths;
  out.touch_carries = touch_lift();
  // From the first lift as late as it could have begun (an eased lift begins earlier by choice, not
  // need: the same measure as un-eased) to the last load.
  double first = std::numeric_limits<double>::max(), last = 0.0;
  for (const WheelPlan &w : p.wheels) {
    if (!w.held_from_start) {
      first = min(first, w.t_ease > 0.0 ? march_back(p, w.s_clear, w.t_lift_min) : w.s_lift_start);
    }
    last = max(last, w.s_loaded);
  }
  out.planned_crossing_seconds = seconds_between(p, index(first), index(last));

  // Must-be-down: the wheels whose landing a lift waits on -- those that land before it and with
  // which, both up, the robot would not stand. With Curb.RearLiftAtCentreTouchdown a rear corner's
  // lift waits for its side's centre wheel to touch down (touch_suffices_mask), not to take load.
  for (int j = 0; j < n_; ++j) {
    WheelPlan &wj = out.wheels[j];
    wj.must_be_down_mask = 0;
    wj.touch_suffices_mask = 0;
    const int k = index(wj.s_lift_start);
    for (int i = 0; i < n_; ++i) {
      const WheelPlan &wi = p.wheels[i];
      const bool touch_pair =
          touch_lift() && m_.is_centre(i) && (rear_mask_[m_.side(i)] & (1u << j)) != 0;
      if (i == j || (touch_pair ? wi.s_down : wi.s_loaded) > wj.s_lift_start ||
          wj.held_from_start) {
        continue;
      }
      const std::uint32_t set = p.air[k] | (1u << i) | (1u << j);
      const std::uint32_t far_side = p.far_side[k] & ~(1u << i);
      if (!stands(p, query(p, k, set, far_side, 1u << i), b_guess_at(p, k))) {
        wj.must_be_down_mask |= 1u << i;
        if (touch_pair) {
          wj.touch_suffices_mask |= 1u << i;
        }
      }
    }
  }

  struct Event {
    double s;
    std::string text;
  };
  std::vector<Event> events;
  auto state = [&](double s) {
    const ScheduleSample *sm = out.sample_at(s);
    if (!sm) {
      return std::string();
    }
    std::string line = text("base %+.1f", sm->b - b0_);
    line += (sm->pitch_deg != 0.0 || sm->roll_deg != 0.0)
                ? text(" tilt %+.2f/%+.2f", sm->pitch_deg, sm->roll_deg)
                : std::string(" level");
    if (centre_[0] != kNone || centre_[1] != kNone) {
      line += text("  centres %+.1f/%+.1f", sm->x[0] - centre_x0(0), sm->x[1] - centre_x0(1));
    }
    return line + text("  v %.1f", sm->v);
  };
  for (int i = 0; i < n_; ++i) {
    const WheelPlan &w = out.wheels[i];
    std::string must;
    for (int j = 0; j < n_; ++j) {
      if ((w.must_be_down_mask >> j) & 1u) {
        must += (must.empty() ? "; after " : ", ") + leg_name(j) +
                (((w.touch_suffices_mask >> j) & 1u) ? " touches down" : "");
      }
    }
    events.push_back(
        {w.s_lift_start,
         w.held_from_start
             ? text("%7.1f  held   %-12s (up from the start; window %.1f..%.1f)  %s", 0.0,
                    leg_name(i), w.d_up, w.d_down, state(0.0))
             : text("%7.1f  lift   %-12s (clear by %.1f, %.2f s ahead%s)  %s", w.s_lift_start,
                    leg_name(i), w.s_clear, w.t_lift, must, state(w.s_lift_start))});
    events.push_back(
        {w.s_land, text("%7.1f  land   %-12s (past %.1f cm; down %.2f s later, at %.1f)  %s",
                        w.s_land, leg_name(i), w.d_down, w.t_plant, w.s_down, state(w.s_land))});
  }
  if (k0 > 0 || level_in_at_rest_) {
    events.push_back(
        {level_from_s_, text("%7.1f  level  (levelled in from the drive stance %s, %.2f s; the "
                             "stance stands %.2f cm inside its wheels braking or speeding up, %.2f "
                             "standing; a straight level-in %.2f at least)  %s",
                             level_from_s_,
                             level_in_at_rest_        ? "standing still, before it moves"
                             : hold_through_level_in_ ? "at once, holding its speed"
                             : level_in_at_once_      ? "at once"
                                                      : "by here",
                             level_in_seconds_, stance_margin_, stance_static_margin_,
                             level_in_margin_cm_, state(level_from_s_))});
  }
  for (int k = 0; k < num_s_; ++k) {
    if (p.stop[k]) {
      const int kn = min(num_s_ - 1, k + 1);
      events.push_back(
          {s_at(k), text("%7.1f  stop   (planned: at rest %.2f s while the centre wheels re-pose "
                         "%+.1f/%+.1f -> %+.1f/%+.1f and the chassis %+.1f -> %+.1f)  %s",
                         s_at(k), dwell_seconds(p, k), p.x[0][k] - centre_x0(0),
                         p.x[1][k] - centre_x0(1), p.x[0][kn] - centre_x0(0),
                         p.x[1][kn] - centre_x0(1), p.b[k] - b0_, p.b[kn] - b0_, state(s_at(k)))});
    }
  }
  if (tilted) {
    events.push_back(
        {out.tilt_range_cm.x(),
         text("%7.1f  tilt   (eased to %+.2f pitch / %+.2f roll, level again by %.1f)  %s",
              out.tilt_range_cm.x(), max_pitch, max_roll, out.tilt_range_cm.y(),
              state(out.tilt_range_cm.x()))});
  }
  std::stable_sort(events.begin(), events.end(),
                   [](const Event &a, const Event &b) { return a.s < b.s; });
  for (const Event &e : events) {
    out.lines.push_back(e.text);
  }
  // What sets the floor: the slowest sample once risen (planned stops apart; the drive's slowing
  // under the seat apart, said after), and the cap nearest it that holds the speed that low.
  {
    const bool fore = count(p.v_no_fore) == num_s_;
    const std::string floor_line = floor_why(p);
    if (!floor_line.empty()) {
      out.lines.push_back(floor_line);
    }
    // The drive under the seat's forward shifts: each stretch, and the
    // least the base runs there.
    for (int k = 0; fore && k < num_s_;) {
      if (p.cap_by[k] != kCapFore) {
        ++k;
        continue;
      }
      const int a = k;
      double least = p.v[k];
      for (; k < num_s_ && p.cap_by[k] == kCapFore; ++k) {
        least = min(least, p.v[k]);
      }
      out.lines.push_back(
          text("drive slowed under the seat's forward shift from %.0f to %.0f cm: down to %.1f "
               "cm/s, the seat making it up for the rider (ForeSlowDownCmS)",
               s_at(a), s_at(k - 1), least));
    }
  }
  if (plan_debug()) {
    // Each wheel's keep-off window, then one line per sample: its speed and cap, the sets off the
    // ground (as planned / standing still) and on the far side, the failure kind, the corridor and
    // chassis height (over where it began), the centre wheels' fore/aft, the margin, the tilt, and
    // at the planned pose each wheel's distance past the edge (d) and its leg's chassis x-z (xz),
    // in leg order.
    std::string windows = "dbg windows";
    for (int i = 0; i < n_; ++i) {
      windows += text(" %s %.2f %.2f", leg_name(i), d_up_[i], d_down_[i]);
    }
    out.lines.push_back(windows);
    for (int k = max(0, k0 - 1); k < num_s_; ++k) {
      const InstantResult r = m_.evaluate(query(p, k, p.air[k], p.far_side[k]), p.b[k], true);
      std::string d = " d", xz = " xz";
      for (int i = 0; i < n_; ++i) {
        d += text(" %.2f", m_.distance_past(i, s_at(k), r.leg_x[i]));
        xz += text(" %.2f,%.2f", r.leg_x[i], r.leg_z[i]);
      }
      out.lines.push_back(text(
          "dbg %5.0f v %7.3f cap %5.1f by %d air %02x/%02x far %02x fail %d corr %+6.1f..%+6.1f "
          "(L%d H%d) b %+6.1f x %+5.1f/%+5.1f m %6.2f seat %+5.1f tilt %+.5f/%+.5f%s%s%s",
          s_at(k), p.v[k], p.v_cap[k], has(p.cap_by, k) ? p.cap_by[k] : -1, p.air[k],
          p.static_air[k], p.far_side[k], static_cast<int>(p.fail[k]), p.b_lo[k] - b0_,
          p.b_hi[k] - b0_, r.lo_leg, r.hi_leg, p.b[k] - b0_, p.x[0][k], p.x[1][k], p.margin[k],
          has(p.seat_x, k) ? p.seat_x[k] : 0.0, p.pitch[k], p.roll[k], d, xz,
          p.stop[k] ? " STOP" : ""));
    }
  }
}

CurbSchedule Planner::run() {
  const double started = clock_seconds();
  CurbSchedule out;
  std::string why;
  auto done = [&](CurbSchedule &s) -> CurbSchedule & {
    s.plan_ms = 1000.0 * (clock_seconds() - started);
    const std::string head =
        s.is_valid()
            ? text("per-wheel plan: %s; floor %.1f cm/s, margin %.2f cm, corridor %.2f cm, tilt "
                   "%.2f deg (%+.2f pitch, %+.2f roll), %d planned stop%s, crossing %.1f s; "
                   "planned in %.1f ms",
                   plan_class_name(s.plan_class), s.v_floor, s.min_margin, s.narrowest_corridor_cm,
                   s.planned_max_tilt_deg, s.planned_tilt_deg.x(), s.planned_tilt_deg.y(),
                   s.planned_stops, s.planned_stops == 1 ? "" : "s", s.planned_crossing_seconds,
                   s.plan_ms)
            : text("per-wheel plan refused: %s (planned in %.1f ms)", s.summary, s.plan_ms);
    const std::string note =
        s.is_valid() && !tilt_note_.empty() ? "; " + tilt_note_ : std::string();
    s.plan_work = work_;
    s.lines.push_back(head + note);
    append(s.lines, tried_);
    s.lines.push_back(text("plan time: geometry %.1f ms, speed %.1f, paths %.1f, heights %.1f, "
                           "verify %.1f, tilt %.1f; %d instants feasible, work %lld",
                           1000.0 * time_geometry_, 1000.0 * time_speed_, 1000.0 * time_dp_,
                           1000.0 * time_height_, 1000.0 * time_verify_, 1000.0 * time_tilt_,
                           count_feasible_, static_cast<long long>(work_)));
    s.lines.push_back(
        text("plan time by stage: level search %.1f ms, least tilts %.1f, tilted plans %.1f (%d), "
             "ground holds %.1f, output %.1f",
             1000.0 * (time_level_stage_ > 0.0 ? time_level_stage_ : clock_seconds() - started),
             1000.0 * time_least_tilts_, 1000.0 * time_tilt_plans_, count_tilt_plans_,
             1000.0 * time_holds_, 1000.0 * time_output_));
    if (s.is_valid()) {
      s.summary = head + note;
    }
    return s;
  };
  if (!setup(why)) {
    out.plan_class = PlanClass::REFUSED;
    out.summary = why;
    return done(out);
  }

  // Level first: the centre wheels not walking, then walking knots, then
  // the search over their paths.
  struct Knot {
    double xf, x_lift, x_land, xr;
    /**
     * Walked in the air: lifted where the fronts needed it, landed where the rears need it -- no
     * walk on the ground between, at the cost of a longer swing. Tried even once a plan is good
     * enough, for planted_walk_floor_share to choose.
     */
    bool air = false;
    /**
     * The knots are each centre wheel's own offsets from where it began,
     * not fore/afts (the no-walk plan's, all 0, planned held).
     */
    bool from_start = false;
  };
  const Knot knots[] = {{4.0, 0.0, 0.0, -4.0},        {6.0, 0.0, 0.0, -6.0},
                        {8.0, 0.0, 0.0, -8.0},        {12.0, -4.0, 4.0, -12.0},
                        {16.0, -8.0, 8.0, -12.0},     {6.0, 6.0, -6.0, -6.0, true},
                        {8.0, 8.0, -8.0, -8.0, true}, {6.0, 0.0, -6.0, -6.0, true}};
  Plan best;
  bool have_best = false;
  std::vector<Plan> candidates;
  // Of two level plans the better: more floor up to the preferred one (to a quarter of a cm/s),
  // then the wider narrowest corridor, then the more margin -- the plan furthest from its limits,
  // so that a start a little different draws the same. A level plan whose floor reaches the
  // preferred one ends the search for a faster one. The level search keeps looking (the walking
  // knots) while its best level plan's floor is under prefer_floor_share of the floor speed (1.3:
  // about 11.4 cm/s at the default 8.75): a plan's floor is what the drive's lag and the executor's
  // caps then take from, and one close to the floor is not kept in a crossing that has a faster
  // one.
  const double preferred_floor = min(cruise_, prefer_floor_share() * floor_);
  auto headroom = [&](const Plan &p) {
    double corridor = std::numeric_limits<double>::max(),
           margin = std::numeric_limits<double>::max();
    for (int k = index(level_from_s_); k < num_s_ && has(p.b_lo, k); ++k) {
      corridor = min(corridor, p.b_hi[k] - p.b_lo[k]);
      margin = min(margin, p.margin[k]);
    }
    return Vec3d(floor(min(p.v_floor, preferred_floor) * 4.0) / 4.0, corridor, margin);
  };
  auto level_better = [&](const Plan &a, const Plan &b) {
    if (!prefer_floor_on()) {
      return a.v_floor > b.v_floor + 0.05;
    }
    const Vec3d ha = headroom(a), hb = headroom(b);
    if (ha.x() != hb.x()) {
      return ha.x() > hb.x();
    }
    if (abs(ha.y() - hb.y()) > 0.05) {
      return ha.y() > hb.y();
    }
    return ha.z() > hb.z() + 0.05;
  };
  auto enough = [&](const Plan &p) {
    return is_ok(p) && (!prefer_floor_on() || p.v_floor >= preferred_floor - 0.05);
  };
  // A level plan weighed with its seat planned (SeatChoice), as output_eased would run it: its
  // floor is then the crossing's as the robot runs it, the drive slowed under the seat's forward
  // shifts and the seat making that up for the rider -- a plan that leans on the seat gains there,
  // one that waits on it does not. Where its seat does not plan, the plan as it is (the executor's
  // free seat).
  const bool seat_choice = seat_choice_on() && seat_path_on() && in_.model.seat.shifts();
  // (By the planner Pl: this one, or a fork.)
  auto with_seat_on = [&](const Planner &pl, Plan &p) {
    if (!seat_choice || p.seat_weighed || !is_ok(p)) {
      return;
    }
    Plan seated = p;
    p.seat_weighed = true;
    if (!pl.plan_seat(seated)) {
      pl.tried_.push_back(text("%s: its seat did not plan; weighed without", p.name));
      return;
    }
    pl.tried_.push_back(text("%s weighed with its seat planned: floor %.1f cm/s (%.1f without)",
                             p.name, seated.v_floor, p.v_floor));
    seated.seat_weighed = true;
    p = std::move(seated);
  };
  auto with_seat = [&](Plan &p) { with_seat_on(*this, p); };
  // may_keep false: offered as tried, never kept over the best.
  auto offer = [&](Plan &p, bool may_keep = true) {
    with_seat(p);
    candidates.push_back(p);
    int kinds[5] = {0, 0, 0, 0, 0};
    for (Fail f : p.fail) {
      ++kinds[static_cast<int>(f)];
    }
    std::string height_note;
    for (int k = 0; k < num_s_ && height_note.empty(); ++k) {
      if (p.fail[k] == Fail::HEIGHT) {
        height_note = text("; height fails first at %.0f cm:", s_at(k));
        for (int j = max(0, k - 3); j <= min(num_s_ - 1, k + 3); ++j) {
          height_note += text(" [%.1f..%.1f v%.0f]", p.b_lo[j] - b0_, p.b_hi[j] - b0_, p.v[j]);
        }
      }
    }
    tried_.push_back(text("tried %s: %s, floor %.1f cm/s; failing samples: %d standing, %d slow, "
                          "%d height, %d verify%s%s%s",
                          p.name, is_ok(p) ? "level" : "not level", p.v_floor, kinds[1], kinds[2],
                          kinds[3], kinds[4], p.first_fail != kNone ? "; first: " : "",
                          p.first_fail != kNone ? describe_fail(p, p.first_fail) : "",
                          height_note));
    if (plan_debug_offers() && count(p.wheels) == n_ && count(p.v) == num_s_) {
      std::string timing = text("dbgoffer (%s) timing", p.name);
      for (int i = 0; i < n_; ++i) {
        const WheelPlan &w = p.wheels[i];
        timing += text(" | %s lift %.1f clear %.1f land %.1f down %.1f loaded %.1f",
                       in_.legs[i].name, w.s_lift_start, w.s_clear, w.s_land, w.s_down, w.s_loaded);
      }
      tried_.push_back(timing);
      const int kf = p.first_fail != kNone ? p.first_fail : index(level_from_s_);
      for (int k = max(0, kf - 40); k <= min(num_s_ - 1, kf + 60); k += 2) {
        tried_.push_back(text("dbgoffer (%s) %4d v %5.1f air %02x far %02x x %+5.1f/%+5.1f fail %d",
                              p.name, k, p.v[k], has(p.air, k) ? p.air[k] : 0u,
                              has(p.far_side, k) ? p.far_side[k] : 0u,
                              has(p.x[0], k) ? p.x[0][k] : 0.0, has(p.x[1], k) ? p.x[1][k] : 0.0,
                              static_cast<int>(p.fail[k])));
      }
    }
    bool better = !have_best;
    if (!better) {
      const bool a = is_ok(p), b = is_ok(best);
      better = a != b ? a : (a ? level_better(p, best) : p.fails_less_than(best));
    }
    if (better && may_keep) {
      best = p;
      have_best = true;
    }
  };
  const bool walk = centre_[0] != kNone || centre_[1] != kNone;
  // The no-walk plan is a knot set too -- each centre wheel where it began -- so that the ground
  // hold (hold_kept) can plan it again held, kept or not (unweighed, as planned).
  Plan no_walk;
  bool no_walk_planned = false;
  auto tag_no_walk = [&](Plan &p) {
    if (!walk) {
      return;
    }
    p.from_knots = true;
    p.knot[0] = p.knot[1] = p.knot[2] = p.knot[3] = 0.0;
    p.knot_from_start = true;
    p.knot_per_side = p.knot_drop_walk = false;
    p.knot_label = "no walk";
    no_walk = p;
    no_walk_planned = true;
  };
  // A knot set planned: walked smoothly and as before; the smooth walk is kept unless it does not
  // verify or plans a floor more than smooth_walk_floor_share under the other's. Returns whether
  // either walk had paths; out_kept is the one kept. (By the planner Pl: this one, or a fork.)
  auto plan_knots_once = [&](const Planner &pl, const Knot &failed_at, const std::string &label,
                             Plan &out_kept, bool per_side, bool drop_walk) {
    Plan walked[2];
    bool walked_planned[2] = {false, false};
    for (int smooth = 0; smooth < (walk_smooth_cm() > 0.0 ? 2 : 1); ++smooth) {
      Plan &p = walked[smooth];
      pl.init_plan(p, label);
      bool ok = true;
      // (A planner stopped -- the other grid's plan kept, or the plan no longer
      // wanted -- leaves off: its plan is not kept.)
      for (int round = 0; round < 4 && ok && !pl.stopped(); ++round) {
        pl.speed_envelope(p);
        ok =
            pl.centre_paths_knots(p, failed_at.xf, failed_at.x_lift, failed_at.x_land, failed_at.xr,
                                  smooth == 1, per_side, drop_walk, failed_at.from_start);
        if (ok && round > 0) {
          p.height_ok = pl.height_path(p);
          p.built = true;
        }
      }
      if (pl.stopped()) {
        // (Not finished: no plan of it.)
        return false;
      }
      if (!ok) {
        pl.tried_.push_back(text("tried %s %+.0f/%+.0f/%+.0f/%+.0f%s: no paths: %s", label,
                                 failed_at.xf, failed_at.x_lift, failed_at.x_land, failed_at.xr,
                                 smooth ? " smooth" : "", p.fail_why));
        continue;
      }
      pl.speed_envelope(p);
      p.height_ok = pl.height_path(p);
      pl.verify_plan(p);
      p.first_fail = pl.first_fail_of(p);
      p.name = text("%s %+.0f/%+.0f/%+.0f/%+.0f%s%s", label, failed_at.xf, failed_at.x_lift,
                    failed_at.x_land, failed_at.xr, smooth ? " smooth" : "",
                    p.ground_held ? " held" : "");
      walked_planned[smooth] = true;
    }
    if (!walked_planned[0] && !walked_planned[1]) {
      return false;
    }
    const bool smooth_kept =
        walked_planned[1] &&
        (!walked_planned[0] ||
         (is_ok(walked[1]) && (!is_ok(walked[0]) || walked[1].v_floor >= smooth_walk_floor_share() *
                                                                             walked[0].v_floor)));
    if (walked_planned[0] && walked_planned[1]) {
      // The other is reported as tried.
      const Plan &other = walked[smooth_kept ? 0 : 1];
      pl.tried_.push_back(text("tried %s: %s, floor %.1f cm/s (the %s walk kept)", other.name,
                               is_ok(other) ? "level" : "not level", other.v_floor,
                               smooth_kept ? "smooth" : "plain"));
    }
    out_kept = walked[smooth_kept ? 1 : 0];
    return true;
  };
  // The search plans without the ground hold (Curb.CentreGroundHoldCm):
  // the plan it keeps is planned again with it at the end (hold_kept).
  auto plan_knots = [&](const Knot &failed_at, const std::string &label, Plan &out_kept,
                        bool per_side = false, bool drop_walk = false,
                        const Planner *on = nullptr) {
    const Planner &pl = on ? *on : *this;
    ValueFor<bool> no_hold(pl.ground_hold_off_, true);
    const bool ok = plan_knots_once(pl, failed_at, label, out_kept, per_side, drop_walk);
    if (ok) {
      out_kept.from_knots = true;
      out_kept.knot[0] = failed_at.xf;
      out_kept.knot[1] = failed_at.x_lift;
      out_kept.knot[2] = failed_at.x_land;
      out_kept.knot[3] = failed_at.xr;
      out_kept.knot_per_side = per_side;
      out_kept.knot_drop_walk = drop_walk;
      out_kept.knot_from_start = failed_at.from_start;
      out_kept.knot_label = label;
    }
    return ok;
  };
  // With the hand-off and Curb.CentreGroundHoldCm (up or down a curb): the level plan kept, if
  // its centre wheels walk knots, and the choreography, if it planned level, planned again with the
  // centre wheels standing still on the ground while the rear corners are up; the faster of those
  // kept where its floor is at least Curb.CentreGroundHoldFloorShare of the plan's -- the walk
  // spares the seat, which the plan's floor does not weigh (and, standing the support's edge
  // further aft, can let the choreography go faster than it did). Only these: the search is not
  // made longer by it. A held plan that fails for its heights or its verify where the hold stands a
  // centre wheel deeper than the plan it refines (Unheld): that wheel's hold made shallower
  // (ground_hold_aft_most_x_) to kGroundHoldBackOffCm short of where it stood there, for the plan
  // to be made again. False where no hold stood deeper there. (On the planner Pl: this one, or a
  // fork.)
  auto shallower_hold_on = [&](const Planner &pl, const Plan &held, const Plan &unheld) {
    const int failed_at = held.first_fail;
    if (failed_at == kNone ||
        (held.fail[failed_at] != Fail::HEIGHT && held.fail[failed_at] != Fail::VERIFY)) {
      return false;
    }
    bool tighter = false;
    for (int side = 0; side < 2; ++side) {
      if (centre_[side] == kNone || !has(held.x[side], failed_at) ||
          !has(unheld.x[side], failed_at)) {
        continue;
      }
      // Over the stretch up to the failure (the corridor falls as the wheel
      // walks there): the deepest the hold stood it.
      double deep = held.x[side][failed_at];
      for (int k = max(0, failed_at - kGroundHoldLookBackSamples); k <= failed_at; ++k) {
        deep = min(deep, held.x[side][k]);
      }
      if (deep < unheld.x[side][failed_at] - 1.0 &&
          deep + kGroundHoldBackOffCm > pl.ground_hold_aft_most_x_[side]) {
        pl.ground_hold_aft_most_x_[side] = deep + kGroundHoldBackOffCm;
        tighter = true;
      }
    }
    return tighter;
  };
  auto shallower_hold = [&](const Plan &held, const Plan &unheld) {
    return shallower_hold_on(*this, held, unheld);
  };
  Plan chor_plan;
  bool chor_level = false;
  auto hold_kept = [&]() {
    const double hold_started = clock_seconds();
    const OnExit at_end6([&] { time_holds_ += clock_seconds() - hold_started; });
    if (!is_ok(best) || stopped() || centre_ground_hold_cm() <= 0.0 || !hand_off()) {
      return;
    }
    // The plan kept, the choreography where it planned level and the
    // no-walk plan, each knot set once.
    SmallVector<const Plan *, 3> from;
    auto same_knots = [](const Plan &a, const Plan &b) {
      return a.knot_label == b.knot_label && std::memcmp(a.knot, b.knot, sizeof(a.knot)) == 0 &&
             a.knot_per_side == b.knot_per_side && a.knot_drop_walk == b.knot_drop_walk &&
             a.knot_from_start == b.knot_from_start;
    };
    auto add_from = [&](const Plan &f) {
      if (!f.from_knots) {
        return;
      }
      for (const Plan *g : from) {
        if (same_knots(*g, f)) {
          return;
        }
      }
      from.push_back(&f);
    };
    add_from(best);
    if (chor_level) {
      add_from(chor_plan);
    }
    if (no_walk_planned) {
      add_from(no_walk);
    }
    if (count(from) == 0) {
      tried_.push_back(
          text("%s: no ground hold tried (its centre paths are not a knot set)", best.name));
      return;
    }
    // (Nor one standing near the margin's floor over longer than the plan it would replace: the
    // hand-off's own guard, as the choreography's, each held plan judged by its own.)
    const double near_side = t_.min_stability_margin + kHandOffNearMarginCm;
    const double near_best = low_margin_cm(best, near_side);
    ValueFor<bool> hold(ground_hold_off_, false);
    std::vector<Plan> held_ok;
    // Each with its landing where its knots have it and, with Curb.CentreGroundHoldLandCm, that
    // much either side: held on the ground after it, a centre wheel landed further forward (sooner)
    // leaves the rear corner a longer run-up to the curb, and one landed further aft has the
    // support reach further back as the rears lift right after.
    struct HoldTry {
      const Plan *f;
      double land;
    };
    SmallVector<HoldTry, 9> tries;
    const double land_step = max(0.0, static_cast<double>(setting_centre_ground_hold_land.get()));
    for (const Plan *f : from) {
      tries.push_back({f, f->knot[2]});
      if (land_step > 0.0) {
        tries.push_back({f, f->knot[2] + land_step});
        tries.push_back({f, f->knot[2] - land_step});
      }
    }
    // (The share a held plan's floor keeps of the plan's, below.)
    const double share_now =
        clamp(static_cast<double>(setting_centre_ground_hold_floor_share.get()), 0.0, 1.0);
    // Each by the planner Pl (this one, or a fork: Curb.PlanForks, all
    // at once, joined in their order), its level held plans to out_ok.
    auto hold_one = [&](const Planner &pl, const HoldTry &ht, std::vector<Plan> &out_ok) {
      const Plan *f = ht.f;
      Knot failed_at{f->knot[0], f->knot[1], ht.land, f->knot[3]};
      failed_at.from_start = f->knot_from_start;
      // Held from where Curb.CentreGroundHoldFrom has the stand begin; where that does not plan
      // level, or plans under the share of the plan's floor kept, again from the load (as before).
      SmallVector<int, 2> froms;
      froms.push_back(setting_centre_ground_hold_from.get());
      if (froms[0] != 0) {
        froms.push_back(0);
      }
      for (const int hold_start : froms) {
        ValueFor<int> from_now(pl.ground_hold_from_now_, hold_start);
        Plan held;
        bool any_held = false;
        // Where it does not plan level for a corridor its hold stood too deep for (shallower_hold),
        // planned again with the wheel held shallower there, up to kGroundHoldTries times.
        for (int Try = 0; Try < kGroundHoldTries && !pl.stopped(); ++Try) {
          Plan again;
          if (!plan_knots_once(pl, failed_at, f->knot_label, again, f->knot_per_side,
                               f->knot_drop_walk) ||
              !again.ground_held) {
            break;
          }
          // Weighed as the plan it would replace was: with its seat planned,
          // or without.
          if (best.seat_weighed) {
            with_seat_on(pl, again);
          }
          held = std::move(again);
          any_held = true;
          if (abs(ht.land - f->knot[2]) > 1e-6) {
            held.name += text(" landing %+.0f", ht.land - f->knot[2]);
          }
          if (hold_start != froms[0]) {
            held.name += " from its load";
          }
          pl.tried_.push_back(
              text("tried %s%s: %s, floor %.1f cm/s", held.name,
                   Try > 0 ? text(" (shallower, %d)", Try) : "",
                   is_ok(held) ? "level"
                   : held.first_fail != kNone
                       ? text("not level (%s)", pl.describe_fail(held, held.first_fail))
                       : "not level",
                   held.v_floor));
          if (plan_debug_offers()) {
            pl.tried_.push_back(text("dbghold (%s) %s", held.name, pl.floor_why(held)));
          }
          if (plan_debug_offers() && !is_ok(held) && held.first_fail != kNone) {
            for (int k = max(0, held.first_fail - 30); k <= min(num_s_ - 1, held.first_fail + 10);
                 ++k) {
              pl.tried_.push_back(
                  text("dbghold (%s) %4d v %5.1f air %02x x %+5.1f/%+5.1f band %+6.1f..%+6.1f b "
                       "%+6.1f fail %d",
                       held.name, k, held.v[k], held.air[k], has(held.x[0], k) ? held.x[0][k] : 0.0,
                       has(held.x[1], k) ? held.x[1][k] : 0.0, held.b_lo[k] - b0_,
                       held.b_hi[k] - b0_, held.b[k] - b0_, static_cast<int>(held.fail[k])));
            }
          }
          if (is_ok(held) || !shallower_hold_on(pl, held, *f)) {
            break;
          }
        }
        pl.ground_hold_aft_most_x_[0] = pl.ground_hold_aft_most_x_[1] = -kNoValue;
        if (!any_held) {
          pl.tried_.push_back(text("%s: no ground hold planned%s", f->name,
                                   hold_start != froms[0] ? " from its load" : ""));
          continue;
        }
        if (!is_ok(held)) {
          continue;
        }
        const double mine = pl.low_margin_cm(held, near_side);
        if (mine > near_best + kHandOffNearMarginExtraCm) {
          pl.tried_.push_back(text("%s stands within %.1f cm of the margin's floor over %.0f cm of "
                                   "travel against %s's %.0f: not kept",
                                   held.name, kHandOffNearMarginCm, mine, best.name, near_best));
          continue;
        }
        const bool keeps = held.v_floor >= share_now * best.v_floor - 1e-6;
        out_ok.push_back(std::move(held));
        if (keeps) {
          break;
        }
      }
    };
    const int hold_forks = forks_now();
    for (int t0 = 0; t0 < count(tries); t0 += hold_forks) {
      const int num = min(hold_forks, count(tries) - t0);
      if (num == 1) {
        hold_one(*this, tries[t0], held_ok);
        continue;
      }
      std::vector<std::unique_ptr<Planner>> fs;
      std::vector<std::vector<Plan>> oks;
      oks.resize(num);
      for (int i = 0; i < num; ++i) {
        fs.push_back(fork());
      }
      parallel_for(num, [&](int i) { hold_one(*fs[i], tries[t0 + i], oks[i]); });
      for (int i = 0; i < num; ++i) {
        join(*fs[i], true);
        append(held_ok, std::move(oks[i]));
      }
    }
    const double share =
        clamp(static_cast<double>(setting_centre_ground_hold_floor_share.get()), 0.0, 1.0);
    // How long each takes over the crossing, to the same point -- the last of their wheels'
    // landings taken -- with the drive slowed under its seat's forward shifts (which its floor
    // leaves out, and which the held walk spares): the held plan kept the quickest so, and kept
    // over the plan where its floor is no less than Share of it, or it crosses no slower, or the
    // plan's seat did not plan (its floor is one the seat will not let the robot keep) where the
    // held one's did.
    double last_all = level_from_s_;
    for (const WheelPlan &w : best.wheels) {
      last_all = max(last_all, w.s_loaded);
    }
    for (const Plan &p : held_ok) {
      for (const WheelPlan &w : p.wheels) {
        last_all = max(last_all, w.s_loaded);
      }
    }
    const int k_end = min(index(last_all), num_s_ - 1);
    auto crossing = [&](const Plan &p) { return seconds_between(p, index(level_from_s_), k_end); };
    // (The quickest of those it would keep: a quicker one under the share
    // does not stand in for a slower one over it.)
    const double best_s = crossing(best);
    auto keeps = [&](const Plan &h) {
      return h.v_floor >= share * best.v_floor - 1e-6 || crossing(h) <= best_s + 1e-6 ||
             (best.seat_weighed && !best.seat_planned && h.seat_planned);
    };
    int quickest = kNone;
    for (int pass = 0; pass < 2 && quickest == kNone; ++pass) {
      for (int h = 0; h < count(held_ok); ++h) {
        if ((pass == 1 || keeps(held_ok[h])) &&
            (quickest == kNone || crossing(held_ok[h]) < crossing(held_ok[quickest]) - 1e-6)) {
          quickest = h;
        }
      }
    }
    const bool any = quickest != kNone;
    Plan fastest;
    if (any) {
      fastest = std::move(held_ok[quickest]);
    }
    const double held_s = any ? crossing(fastest) : 0.0;
    const bool honest = best.seat_weighed && !best.seat_planned && any && fastest.seat_planned;
    if (any) {
      tried_.push_back(
          text("%s: crossing %.2f s (%s: %.2f s)", fastest.name, held_s, best.name, best_s));
    }
    if (any && keeps(fastest)) {
      tried_.push_back(text(
          "kept %s: level, floor %.1f cm/s, its centre wheels held on the ground (%s: %.1f cm/s%s)",
          fastest.name, fastest.v_floor, best.name, best.v_floor,
          honest ? ", its seat not planned" : ""));
      best = std::move(fastest);
    } else if (any) {
      tried_.push_back(text("%s not kept: its floor %.1f cm/s is under %.2f of %s's %.1f",
                            fastest.name, fastest.v_floor, share, best.name, best.v_floor));
    }
  };
  // The same for a tilted plan (no level one) -- and a level one slowed (LEVEL_SLOWED) -- in place:
  // its speeds, tilt, stops and everything up to each centre wheel's landing as they are -- the
  // tilt's easings are timed on those speeds -- and from the landing on the wheel held on the
  // ground; its heights planned again, kept where it verifies.
  auto hold_tilted = [&](Plan &tilt) {
    const double hold_started = clock_seconds();
    const OnExit at_end7([&] { time_holds_ += clock_seconds() - hold_started; });
    if (stopped() || centre_ground_hold_cm() <= 0.0 || !hand_off()) {
      return;
    }
    ValueFor<bool> hold(ground_hold_off_, false);
    const double css = max(0.1, static_cast<double>(t_.center_shift_speed));
    Plan held;
    bool verified = false;
    // (As hold_kept: made again with the hold shallower where it stood too deep for the corridor,
    // up to kGroundHoldTries times -- and, where it does not verify so, held from the load.)
    ValueFor<int> from_now(ground_hold_from_now_, setting_centre_ground_hold_from.get());
    for (int Try = 0; Try < 2 * kGroundHoldTries && !stopped(); ++Try) {
      if (Try == kGroundHoldTries) {
        if (ground_hold_from_now_ == 0) {
          break;
        }
        ground_hold_from_now_ = 0;
        ground_hold_aft_most_x_[0] = ground_hold_aft_most_x_[1] = -kNoValue;
      }
      held = tilt;
      held.ground_held = false;
      compute_geometry(held);
      compute_timing(held);
      for (int side = 0; side < 2; ++side) {
        const int leg = centre_[side];
        if (leg == kNone || count(held.x[side]) != num_s_) {
          continue;
        }
        const Vec2d reach = centre_reach_x(side);
        const int kl = ground_hold_start_k(held, side, 0.0, 0.0);
        std::vector<Vec2d> bands;
        std::vector<double> up, down;
        bands.resize(num_s_);
        up.assign(num_s_, 0.0);
        down.assign(num_s_, 0.0);
        for (int k = 0; k < num_s_; ++k) {
          const double x = held.x[side][k];
          bands[k] = k < kl || k == num_s_ - 1 ? Vec2d(x - 0.01, x + 0.01)
                                               : Vec2d(reach.x() - 0.01, reach.y() + 0.01);
          if (k > 0) {
            const double step = ds_ * css / max(kMinTimingSpeed, max(held.v[k], held.v[k - 1]));
            up[k] = is_dwell(held, k) ? 1e6 : step;
            down[k] = is_dwell(held, k) ? 1e6 : min(step, aft_walk_per_cm() * ds_);
          }
        }
        const std::vector<double> wish = held.x[side];
        ground_hold_path(held, held, side, bands, up, down, wish, 0.0, 0.0);
      }
      if (!held.ground_held) {
        if (Try < kGroundHoldTries) {
          // (Held from the load next.)
          Try = kGroundHoldTries - 1;
          continue;
        }
        break;
      }
      compute_geometry(held);
      compute_timing(held);
      for (int k = 0; k < num_s_; ++k) {
        held.fail[k] = held.fail[k] == Fail::HEIGHT || held.fail[k] == Fail::VERIFY ? Fail::NONE
                                                                                    : held.fail[k];
      }
      held.height_ok = height_path(held);
      verify_plan(held);
      held.first_fail = first_fail_of(held);
      held.name = tilt.name + " held";
      if (is_ok(held)) {
        verified = true;
        break;
      }
      tried_.push_back(text(
          "%s (in place%s%s) not kept: %s", held.name,
          ground_hold_from_now_ == 0 ? ", from its load" : "",
          Try % kGroundHoldTries > 0 ? text(", shallower %d", Try % kGroundHoldTries) : "",
          held.first_fail != kNone ? describe_fail(held, held.first_fail) : "does not verify"));
      if (!shallower_hold(held, tilt)) {
        // (Held from the load next, where it was not already.)
        Try = Try < kGroundHoldTries ? kGroundHoldTries - 1 : 2 * kGroundHoldTries;
      }
    }
    ground_hold_aft_most_x_[0] = ground_hold_aft_most_x_[1] = -kNoValue;
    if (!verified) {
      if (!held.ground_held) {
        tried_.push_back(text("%s (in place): no ground hold planned", tilt.name));
      }
      return;
    }
    // (Nor where it stands near the margin's floor over longer than the
    // plan it would replace, as hold_kept.)
    const double near_side = t_.min_stability_margin + kHandOffNearMarginCm;
    const double mine = low_margin_cm(held, near_side), theirs = low_margin_cm(tilt, near_side);
    if (mine > theirs + kHandOffNearMarginExtraCm) {
      tried_.push_back(text("%s (in place) stands within %.1f cm of the margin's floor over %.0f "
                            "cm of travel against %.0f: not kept",
                            held.name, kHandOffNearMarginCm, mine, theirs));
      return;
    }
    // Verified with the seat where it was; the output plans it again for
    // the support the hold gives (the seat as any tilted plan's).
    tried_.push_back(text("%s (in place) kept: verifies", held.name));
    held.seat_weighed = false;
    held.seat_planned = false;
    tilt = std::move(held);
  };
  // The choreography (Curb.Choreography): the centre wheels walked through the crossing -- forward
  // while a front corner is up, aft while a rear one is -- tried first and kept whenever it is
  // level and its floor is at least planted_walk_floor_share of the no-walk plan's: the support's
  // edge carried under the mass is what balances the lifts, and the walk keeps the motion
  // continuous.
  double x0 = 0.0;
  int sides = 0;
  for (int side = 0; side < 2; ++side) {
    if (centre_[side] != kNone) {
      x0 += centre_x0(side);
      ++sides;
    }
  }
  x0 /= max(1, sides);
  // Down a curb (Curb.ChoreographyDown): where they began but for
  // the walk aft to lift, from as their front sets down.
  const bool down = !m_.is_climb() && choreography_down_on();
  const Knot chor = down ? Knot{x0, x0 + choreography_cm(setting_choreography_down_lift), x0, x0}
                         : Knot{choreography_cm(setting_choreography_front) - x0,
                                choreography_cm(setting_choreography_lift) - x0,
                                choreography_cm(setting_choreography_land) - x0,
                                choreography_cm(setting_choreography_rear) - x0};
  const char *chor_label = down ? "choreography down" : "choreography";
  const Knot chor_up{x0, x0 + choreography_cm(setting_choreography_up_lift), x0, x0};
  const bool try_chor = walk && in_.try_knots && choreography_on();
  const bool try_chor_up = try_chor && m_.is_climb() && choreography_up_on() && !hand_off();
  // (Curb.PlanForks: the no-walk plan and the choreographies planned at once, on forks, each taken
  // below where one at a time plans it -- its work and lines then.)
  struct FirstAhead {
    bool run = false;
    bool ok = false;
    Plan p;
    std::unique_ptr<Planner> f;
  };
  FirstAhead first_ahead[3];
  if (forks_now() > 1 &&
      (in_.try_no_walk ? 1 : 0) + (try_chor ? 1 : 0) + (try_chor_up ? 1 : 0) > 1 && !stopped()) {
    first_ahead[0].run = in_.try_no_walk;
    first_ahead[1].run = try_chor;
    first_ahead[2].run = try_chor_up;
    for (FirstAhead &a : first_ahead) {
      if (a.run) {
        a.f = fork();
      }
    }
    parallel_for(3, [&](int i) {
      FirstAhead &a = first_ahead[i];
      if (!a.run) {
        return;
      }
      if (i == 0) {
        a.f->init_plan(a.p, "no walk");
        a.f->evaluate(a.p, false);
        a.ok = true;
      } else {
        a.ok = i == 1 ? plan_knots(chor, chor_label, a.p, /*per_side=*/true, /*drop_walk=*/down,
                                   a.f.get())
                      : plan_knots(chor_up, "choreography up", a.p, /*per_side=*/true,
                                   /* drop_walk= */ true, a.f.get());
      }
    });
    for (FirstAhead &a : first_ahead) {
      if (a.run) {
        join(*a.f, false);
      }
    }
  }
  // Taken where one at a time makes it, or made here.
  auto take_first = [&](int i, Plan &taken, const std::function<bool(Plan &)> &make) {
    FirstAhead &a = first_ahead[i];
    if (!a.run) {
      return make(taken);
    }
    join(*a.f, true);
    taken = std::move(a.p);
    return a.ok;
  };
  if (in_.try_no_walk) {
    Plan p;
    take_first(0, p, [&](Plan &q) {
      init_plan(q, "no walk");
      evaluate(q, false);
      return true;
    });
    tag_no_walk(p);
    offer(p);
  }
  bool choreographed = false;
  if (try_chor && !stopped()) {
    Plan kept;
    if (take_first(1, kept, [&](Plan &q) {
          return plan_knots(chor, chor_label, q, /*per_side=*/true, /*drop_walk=*/down);
        })) {
      chor_level = is_ok(kept);
      chor_plan = kept;
      // Weighed with its seat, as the no-walk plan was; a level one under the share is then not
      // kept over it on its corridor or margin either (before, Offer could keep it so).
      with_seat(kept);
      // (Up a curb with Curb.ClimbCentreHandOff, kept whenever level -- its walk is what spares the
      // seat -- unless it stands near the margin's floor longer than the plan it would replace: a
      // long stretch there with wheels up, as an oblique climb lifting both centre wheels with a
      // front still up, left the robot nearly tipping on a grade.)
      bool hand_off_keeps = false;
      if (hand_off() && is_ok(kept)) {
        const double near_side = t_.min_stability_margin + kHandOffNearMarginCm;
        const double mine = low_margin_cm(kept, near_side);
        const double theirs = have_best && is_ok(best) ? low_margin_cm(best, near_side)
                                                       : std::numeric_limits<double>::max();
        hand_off_keeps = mine <= theirs + kHandOffNearMarginExtraCm;
        if (!hand_off_keeps) {
          tried_.push_back(text("%s stands within %.1f cm of the margin's floor over %.0f cm of "
                                "travel against %s's %.0f: not kept for the hand-off",
                                kept.name, kHandOffNearMarginCm, mine, best.name, theirs));
        }
      }
      // (Planned again held all the same where it planned level: hold_kept
      // judges the held plan by its own margins.)
      const bool fast = hand_off()
                            ? (hand_off_keeps || !have_best || !is_ok(best))
                            : (!have_best || !is_ok(best) ||
                               kept.v_floor >= planted_walk_floor_share() * best.v_floor - 1e-6);
      offer(kept, fast || !is_ok(kept) || !seat_choice);
      if (is_ok(kept) && fast) {
        if (best.name != kept.name) {
          tried_.push_back(text("kept %s: level, floor %.1f cm/s, its centre wheels walking %.1f "
                                "cm on the ground (%s: %.1f cm/s)",
                                kept.name, kept.v_floor, planted_walk_cm(kept), best.name,
                                best.v_floor));
        }
        best = kept;
        choreographed = true;
      } else if (is_ok(kept) && !hand_off()) {
        tried_.push_back(
            text("%s level but its floor %.1f cm/s is under %.2f of %s's %.1f: not kept", kept.name,
                 kept.v_floor, planted_walk_floor_share(), best.name, best.v_floor));
      } else if (is_ok(kept)) {
        // (With the hand-off the floor's share is not what chooses: it was not kept for the
        // hand-off, and the line that says why is logged where that is decided.)
        tried_.push_back(text("%s level (floor %.1f cm/s; %s: %.1f): not kept for the hand-off",
                              kept.name, kept.v_floor, best.name, best.v_floor));
      }
    }
    // Up a curb (Curb.ChoreographyUp) the walk as down one -- where they began but for the walk aft
    // to lift, from as their front sets down -- tried as well, and kept only where it plans a
    // faster floor than the plan kept so far: the walk is there for the speed.
    Plan up;
    if (try_chor_up && !stopped() && take_first(2, up, [&](Plan &q) {
          return plan_knots(chor_up, "choreography up", q, /*per_side=*/true, /*drop_walk=*/true);
        })) {
      with_seat(up);
      const bool faster =
          is_ok(up) && (!have_best || !is_ok(best) || up.v_floor > best.v_floor + 0.25);
      offer(up, /*may_keep=*/false);
      if (faster) {
        tried_.push_back(text("kept %s: level, floor %.1f cm/s, its centre wheels walking %.1f cm "
                              "on the ground (%s: %.1f cm/s)",
                              up.name, up.v_floor, planted_walk_cm(up), best.name, best.v_floor));
        best = up;
        choreographed = true;
      } else if (is_ok(up)) {
        tried_.push_back(
            text("%s level but its floor %.1f cm/s is no faster than %s's %.1f: not kept", up.name,
                 up.v_floor, best.name, best.v_floor));
      }
    }
  }
  if (walk && in_.try_knots && !enough(best)) {
    // The walks walked in the air are tried even once a plan is good enough, for
    // planted_walk_floor_share to choose; of the rest, no more then.
    std::vector<int> level;
    // (Curb.PlanForks: every knot set planned at once, on forks, and each taken here as one at a
    // time would plan it -- its work and lines then; one this loop passes by leaves only its
    // memos.)
    struct KnotAhead {
      bool ok = false;
      Plan kept;
      std::unique_ptr<Planner> f;
    };
    std::vector<KnotAhead> knot_aheads;
    const int knot_forks = forks_now();
    if (knot_forks > 1 && !stopped()) {
      knot_aheads.resize(static_cast<int>(count(knots)));
      for (int b0 = 0; b0 < count(knot_aheads); b0 += knot_forks) {
        const int num = min(knot_forks, count(knot_aheads) - b0);
        for (int i = 0; i < num; ++i) {
          knot_aheads[b0 + i].f = fork();
        }
        parallel_for(num, [&](int i) {
          KnotAhead &a = knot_aheads[b0 + i];
          a.ok = plan_knots(knots[b0 + i], "knots", a.kept, false, false, a.f.get());
          // (Weighed with its seat there too, as Offer would here.)
          if (a.ok) {
            with_seat_on(*a.f, a.kept);
          }
        });
        for (int i = 0; i < num; ++i) {
          join(*knot_aheads[b0 + i].f, false);
        }
      }
    }
    for (int ki = 0; ki < static_cast<int>(count(knots)); ++ki) {
      const Knot &failed_at = knots[ki];
      if (stopped()) {
        break;
      }
      // (With planted_walk_floor_share 1 nothing would choose them over a
      // plan already good enough: the search ends there, as before.)
      if ((!failed_at.air || planted_walk_floor_share() >= 1.0) && enough(best)) {
        continue;
      }
      Plan kept;
      bool knot_ok = false;
      if (count(knot_aheads) > 0) {
        KnotAhead &a = knot_aheads[ki];
        join(*a.f, true);
        knot_ok = a.ok;
        kept = std::move(a.kept);
      } else {
        knot_ok = plan_knots(failed_at, "knots", kept);
      }
      if (!knot_ok) {
        continue;
      }
      offer(kept);
      if (is_ok(kept)) {
        level.push_back(count(candidates) - 1);
      }
    }
    // Of the level plans fast enough (planted_walk_floor_share of the fastest floor), the one whose
    // centre wheels walk least on the ground: a planted wheel walking fore/aft rolls at another
    // speed than the robot, and meets the ground or leaves it walking. (Not over the choreography,
    // whose walk is the point.)
    const double share = planted_walk_floor_share();
    if (share < 1.0 && count(level) > 1 && !choreographed) {
      double fastest = 0.0;
      for (const int c : level) {
        fastest = max(fastest, candidates[c].v_floor);
      }
      const Plan *calmest = nullptr;
      double least = std::numeric_limits<double>::max();
      for (const int c : level) {
        const Plan &l = candidates[c];
        const double walk_cm = planted_walk_cm(l);
        if (l.v_floor >= share * fastest - 1e-6 && walk_cm < least - 0.5) {
          least = walk_cm;
          calmest = &l;
        }
      }
      if (calmest && calmest->name != best.name) {
        tried_.push_back(text("kept %s: its centre wheels walk %.1f cm on the ground, floor %.1f "
                              "cm/s (%s: %.1f cm, %.1f cm/s)",
                              calmest->name, least, calmest->v_floor, best.name,
                              planted_walk_cm(best), best.v_floor));
        best = *calmest;
      }
    }
  }
  if (walk && in_.try_search && !is_ok(best) && !stopped()) {
    Plan p;
    if (have_best) {
      p = best;
    } else {
      init_plan(p, "search");
    }
    p.name = "search";
    // Not the knots it began from (hold_kept plans a knot plan again).
    p.from_knots = false;
    for (int k = 0; k < num_s_; ++k) {
      p.fail[k] = Fail::NONE;
      p.v_cap[k] = free_cap(k);
    }
    apply_level_in_cap(p);
    // (The search over both wheels' pairs, the costliest part, only
    // here: for a level plan.)
    evaluate(p, true, true);
    offer(p);
  }
  if (!have_best) {
    Plan p;
    init_plan(p, "no walk");
    evaluate(p, false);
    tag_no_walk(p);
    offer(p);
  }
  if (stopped()) {
    return stopped_plan(out);
  }
  hold_kept();
  // A level plan kept that is no knot set -- the search's, where no knots had paths (rolling in
  // fast, a front already up) -- and no held one was kept over it: held in place, as a slowed or
  // tilted plan is.
  if (is_ok(best) && !best.ground_held && !best.from_knots) {
    Plan in_place = best;
    hold_tilted(in_place);
    if (in_place.ground_held && is_ok(in_place)) {
      best = std::move(in_place);
    }
  }
  if (is_ok(best)) {
    output_eased(best, PlanClass::LEVEL, out);
    out.stage = PlanStage::LEVEL;
    out.lines.push_back(
        text("centre wheels: %s, from %+.1f / %+.1f cm", best.name, centre_x0(0), centre_x0(1)));
    return done(out);
  }
  const std::string level_why = describe_fail(best, best.first_fail);
  time_level_stage_ = clock_seconds() - started;
  // From here on no plan is level at its own speeds: where the other grid
  // has one, this one stops (Stopped).
  stage_ = PlanStage::LEVEL_SLOWED;
  if (stopped()) {
    return stopped_plan(out);
  }

  // Then level, slower: a candidate whose samples fail at its own speeds but stand still -- the
  // corridor of chassis heights moving faster than the chassis may follow, an easing or a walk
  // short of time -- planned again slower over them, never under the floor (kSlowTiltShare of its
  // speed there, kSlowTiltPadCm either side, at most kMaxSlowTiltRounds times), before anything is
  // tilted: level first, and slower rather than tilted. The best few candidates (as the fallbacks
  // take them).
  if (slow_before_tilt_on()) {
    // (Those that stand standing still and were built, the kept plan
    // first, then the others failing least.)
    auto slowable = [&](const Plan &c) {
      if (!c.built) {
        return false;
      }
      for (int k = index(level_from_s_); k < num_s_; ++k) {
        if (c.fail[k] == Fail::STATIC) {
          return false;
        }
      }
      return true;
    };
    std::vector<const Plan *> others;
    for (const Plan &c : candidates) {
      if (c.name != best.name && slowable(c)) {
        others.push_back(&c);
      }
    }
    std::stable_sort(others.begin(), others.end(),
                     [](const Plan *a, const Plan *b) { return a->fails_less_than(*b); });
    std::vector<const Plan *> order;
    if (slowable(best)) {
      order.push_back(&best);
    }
    for (const Plan *c : others) {
      if (count(order) >= kMaxFallbackCandidates) {
        break;
      }
      order.push_back(c);
    }
    for (const Plan *c : order) {
      if (stopped()) {
        return stopped_plan(out);
      }
      Plan s = *c;
      const int pad = round_to_int(kSlowTiltPadCm / ds_);
      for (int round = 0; round < kMaxSlowTiltRounds && !is_ok(s) && !stopped(); ++round) {
        bool slowed = false;
        for (int k = index(level_from_s_); k < num_s_; ++k) {
          if (s.fail[k] == Fail::NONE) {
            continue;
          }
          for (int j = max(0, k - pad); j <= min(num_s_ - 1, k + pad); ++j) {
            const double want = max(floor_, kSlowTiltShare * max(s.v[j], floor_));
            if (s.tilt_cap[j] > want + 1e-6 && s.v[j] > floor_ + 1e-6) {
              s.tilt_cap[j] = want;
              slowed = true;
            }
          }
        }
        if (!slowed) {
          break;
        }
        for (int k = 0; k < num_s_; ++k) {
          s.fail[k] = Fail::NONE;
        }
        evaluate(s, false);
      }
      tried_.push_back(text("tried %s slower where it failed: %s, floor %.1f cm/s", c->name,
                            is_ok(s) ? "level" : "not level", s.v_floor));
      // (A plan found is kept though finding it took the work past the
      // planning budget: keep_in_hand.)
      if (is_ok(s) ? !keep_in_hand() : stopped()) {
        return stopped_plan(out);
      }
      if (is_ok(s)) {
        s.name = c->name + ", slower";
        // (Its centre wheels held on the ground in place, as a tilted plan's.)
        hold_tilted(s);
        output_eased(s, PlanClass::LEVEL, out);
        out.stage = PlanStage::LEVEL_SLOWED;
        out.lines.push_back(
            text("centre wheels: %s, from %+.1f / %+.1f cm", s.name, centre_x0(0), centre_x0(1)));
        return done(out);
      }
    }
  }

  // Then the least tilt, over every candidate's centre-wheel paths.
  stage_ = PlanStage::TILT;
  if (stopped()) {
    return stopped_plan(out);
  }
  std::vector<const Plan *> bases;
  bases.push_back(&best);
  for (const Plan &c : candidates) {
    if (c.name != best.name) {
      bases.push_back(&c);
    }
  }
  Plan tilted;
  std::string tilt_why;
  const bool tilt_found = try_tilt(bases, tilted, tilt_why);
  // (A tilted plan found is in hand from here: the planning budget stops neither the search below
  // for a lesser tilt, which ends at the budget by its work limit instead, nor the hold and the
  // seat path of the plan put out.)
  if (tilt_found ? !keep_in_hand() : stopped()) {
    return stopped_plan(out);
  }
  // Then the least tilt again, its plans made slower over the samples that fail at their own speeds
  // (never under the floor; at most kSlowTiltLargerTries tries made larger, kMaxSlowTiltAttempts
  // slowed attempts in all): for a tilt less than the one found at the plans' speeds (by
  // kSlowTiltGainDeg) -- a stretch is not tilted more for want of time the robot can take by
  // slowing, level first, and a plan is not slowed where that does not take its tilt down -- and,
  // where none was found within max_planned_tilt_deg at the plans' speeds, for any up to it
  // (Curb.SlowTiltWhenNone) before the planned stops: a tilt the limit allows is not left for want
  // of the time slowing gives.
  if (slow_before_tilt_on()) {
    double most = 0.0;
    for (int k = 0; tilt_found && k < num_s_; ++k) {
      most = max(most, inclination_deg(tilted.pitch[k], tilted.roll[k]));
    }
    const bool less = tilt_found && most - kSlowTiltGainDeg >= kTiltGridDeg - 1e-9;
    const bool any = !tilt_found && slow_tilt_when_none_on();
    if (less || any) {
      slow_tilt_ = true;
      tilt_ceiling_deg_ = less ? most - kSlowTiltGainDeg : -1.0;
      // (For a lesser tilt than the one in hand, the planning budget is the search's work limit:
      // past it the search makes no more plans and the plan in hand is put out, where a budget stop
      // would refuse it.)
      slow_work_limit_ = any ? work_ + static_cast<std::int64_t>(kSlowTiltWhenNoneWorkShare *
                                                                 static_cast<double>(work_))
                             : (plan_work_budget() > 0 ? max(work_, plan_work_budget()) : -1);
      Plan slow;
      std::string slow_why;
      const std::string fast_note = tilt_note_;
      const bool slow_found = try_tilt(bases, slow, slow_why);
      if (over_slow_work()) {
        slow_why += "; its work spent (SlowTiltWhenNoneWorkShare)";
      }
      slow_tilt_ = false;
      tilt_ceiling_deg_ = -1.0;
      slow_work_limit_ = -1;
      // (A slowed plan found where none was at the plans' speeds is in hand as well: without this
      // the budget could still refuse it, or cut its hold and seat path short.)
      if (slow_found ? !keep_in_hand() : stopped()) {
        return stopped_plan(out);
      }
      if (slow_found) {
        hold_tilted(slow);
        output_eased(slow, PlanClass::TILT, out);
        out.stage = PlanStage::TILT;
        out.lines.push_back(
            tilt_found
                ? text("slowed where its least tilt did not verify at its speeds: %.2f deg of "
                       "inclination, where the plan at its speeds tilted %.2f",
                       out.planned_max_tilt_deg, most)
                : text("slowed where its least tilt did not verify at its speeds: %.2f deg of "
                       "inclination, where the plans at their speeds found no tilt within %.2f",
                       out.planned_max_tilt_deg, static_cast<double>(t_.max_planned_tilt_deg)));
        return done(out);
      }
      tilt_note_ = fast_note;
      if (any) {
        tilt_why += text("; slowed where they failed, none either: %s", slow_why);
      }
    }
  }
  if (tilt_found) {
    hold_tilted(tilted);
    output_eased(tilted, PlanClass::TILT, out);
    out.stage = PlanStage::TILT;
    return done(out);
  }
  // Then, where a stretch has no tilt within the limit, a planned stop
  // there (and the least tilt elsewhere); then level with planned stops.
  stage_ = PlanStage::STOPS;
  if (stopped()) {
    return stopped_plan(out);
  }
  std::string stop_why = "planned stops are not allowed (bAllowPlannedStop)";
  if (t_.allow_planned_stop) {
    Plan with_stops;
    std::string mixed_why;
    if (try_mixed(bases, with_stops, mixed_why)) {
      output_eased(with_stops, PlanClass::PLANNED_STOP, out);
      out.stage = PlanStage::STOPS;
      return done(out);
    }
    if (stopped()) {
      return stopped_plan(out);
    }
    if (try_stops_over(bases, with_stops, stop_why)) {
      output_eased(with_stops, PlanClass::PLANNED_STOP, out);
      out.stage = PlanStage::STOPS;
      return done(out);
    }
  }
  stage_ = PlanStage::REFUSED;
  if (stopped()) {
    return stopped_plan(out);
  }
  output(best, PlanClass::REFUSED, out);
  out.plan_class = PlanClass::REFUSED;
  out.stage = PlanStage::REFUSED;
  out.summary =
      text("no level plan: %s; %s; and no planned stop: %s", level_why, tilt_why, stop_why);
  return done(out);
}

bool Planner::stopped() const {
  if (!stopped_why_.empty()) {
    return true;
  }
  if (give_up_ && give_up_->load(std::memory_order_acquire)) {
    stopped_why_ = "no longer wanted";
    return true;
  }
  // Over the planning budget once no plan is level at its own speeds (a level plan found is never
  // given up for it: the fallback searches are where a refusal spends its time) -- and not once
  // every search has run (Refused: its own reason says more), nor with a fallback plan in hand
  // (plan_in_hand_: it would be refused, or lose its hold and seat path, for work spent after it
  // was found).
  const std::int64_t budget = plan_work_budget();
  if (budget > 0 && stage_ != PlanStage::LEVEL && stage_ != PlanStage::REFUSED && !plan_in_hand_ &&
      work_ > budget) {
    budget_stop_ = true;
    stopped_why_ = text("no plan within the planning budget (%lld instants of the robot evaluated; "
                        "Curb.PlanWorkBudget %lld)",
                        static_cast<long long>(work_), static_cast<long long>(budget));
    return true;
  }
  if (!race_ || !race_->done[1 - slot_].load(std::memory_order_acquire)) {
    return false;
  }
  const int other = 1 - slot_;
  const PlanStage theirs = race_->stage[other];
  if (theirs == PlanStage::REFUSED) {
    // Refused: nothing this grid makes loses to it.
    return false;
  }
  // Their plan outranks anything left to this grid -- and is kept against it whatever this grid's
  // work comes to (off the move always; on it, once this grid's work is enough that theirs can no
  // longer be over its budget against it: it only grows).
  if (static_cast<std::uint8_t>(theirs) > static_cast<std::uint8_t>(stage_) &&
      (!race_->budget || !over_grid_budget(race_->work[other], work_))) {
    stopped_why_ = text("the other grid's plan (%s) ranks above anything left to this one",
                        theirs == PlanStage::LEVEL
                            ? "level"
                            : (theirs == PlanStage::LEVEL_SLOWED
                                   ? "level, slowed"
                                   : (theirs == PlanStage::TILT ? "tilt" : "planned stops")));
    return true;
  }
  if (race_->budget && over_grid_budget(work_, race_->work[other])) {
    stopped_why_ =
        text("its work (%lld) over the budget on the move against the other grid's plan (%lld)",
             static_cast<long long>(work_), static_cast<long long>(race_->work[other]));
    return true;
  }
  return false;
}

CurbSchedule &Planner::stopped_plan(CurbSchedule &out) const {
  out = CurbSchedule();
  out.plan_class = PlanClass::REFUSED;
  out.stage = PlanStage::REFUSED;
  out.summary = kGridStoppedPrefix + stopped_why_;
  out.plan_work = work_;
  return out;
}

bool anchor_plan_origin(PlannerInput &in, double sample_cm, double phase_share) {
  // The travel from the chassis origin to the edge along the heading; the origin moved back by what
  // that falls short of a whole number of samples (under one), at the near surface's height there.
  // The plan's samples then lie at the same places on the terrain from every start -- a start a
  // fraction of a sample further on no longer moves every sample against the terrain, which made a
  // crossing's plan (its class, tilt and floor) turn on a fraction of a centimetre -- and the robot
  // begins under one sample into its plan.
  const Vec2d h = unit(in.heading);
  const double cos = dot(h, in.terrain.edge_normal);
  if (!in.terrain.valid || nearly_zero(h) || cos < 1e-3 || sample_cm <= 0.0) {
    return false;
  }
  const double to_edge = -in.terrain.distance_past_edge(in.origin) / cos;
  if (to_edge <= 0.0) {
    return false;
  }
  const double phase = clamp(phase_share, 0.0, 1.0) * sample_cm;
  const double back = sample_cm * ceil((to_edge - phase) / sample_cm - 1e-9) - (to_edge - phase);
  if (back <= 1e-9) {
    return false;
  }
  const Vec2d was = in.origin;
  in.origin -= h * back;
  in.origin_z += in.terrain.near_side.height_at(in.origin) - in.terrain.near_side.height_at(was);
  return true;
}

void at_plan_origin(PlannerInput &in, const CurbSchedule &plan) {
  in.origin_z +=
      in.terrain.near_side.height_at(plan.origin) - in.terrain.near_side.height_at(in.origin);
  in.origin = plan.origin;
}

bool over_grid_budget(std::int64_t mine, std::int64_t theirs) {
  const double share = grid_budget_share();
  const double over = static_cast<double>(max(0, setting_grid_budget_work.get()));
  return share > 0.0 && static_cast<double>(mine) >
                            share * static_cast<double>(max<std::int64_t>(0, theirs)) + over;
}

bool is_better_plan(const CurbSchedule &a, const CurbSchedule &b) {
  auto rank = [](const CurbSchedule &s) {
    if (!s.is_valid()) {
      return 0;
    }
    if (s.stage != PlanStage::REFUSED) {
      return static_cast<int>(s.stage);
    }
    // A plan that does not say its stage: its class's.
    return s.plan_class == PlanClass::LEVEL
               ? static_cast<int>(PlanStage::LEVEL)
               : static_cast<int>(s.plan_class == PlanClass::TILT ? PlanStage::TILT
                                                                  : PlanStage::STOPS);
  };
  if (rank(a) != rank(b)) {
    return rank(a) > rank(b);
  }
  if (!a.is_valid()) {
    return false;
  }
  if (abs(a.planned_max_tilt_deg - b.planned_max_tilt_deg) > 0.05) {
    return a.planned_max_tilt_deg < b.planned_max_tilt_deg;
  }
  if (a.planned_stops != b.planned_stops) {
    return a.planned_stops < b.planned_stops;
  }
  // The plan with its centre wheels held on the ground where its floor is as near the other's as
  // hold_kept keeps a held plan by (the grids are to agree, the hold not left to where the samples
  // fell).
  if (a.centres_held != b.centres_held) {
    const CurbSchedule &held = a.centres_held ? a : b;
    const CurbSchedule &not_ = a.centres_held ? b : a;
    const double share =
        clamp(static_cast<double>(setting_centre_ground_hold_floor_share.get()), 0.0, 1.0);
    if (held.v_floor >= share * not_.v_floor - 1e-6) {
      return a.centres_held;
    }
  }
  return a.v_floor > b.v_floor + 0.05;
}

static CurbSchedule plan_crossing_on(const PlannerInput &in,
                                     const std::atomic<bool> *give_up = nullptr) {
  // The plan's samples laid on the terrain (anchor_plan_origin): where the robot stands no longer
  // decides where they fall against the edge. A plan sampled every centimetre still turns on where
  // its samples fall, so it is made twice, side by side -- the edge on a sample, and half a sample
  // past one -- and the better kept (is_better_plan): the same two grids from every start, and a
  // crossing planned on either of them.
  const int anchor = setting_anchor_grid.get();
  if (anchor >= 2) {
    PlannerInput inputs[2] = {in, in};
    const bool anchored[2] = {anchor_plan_origin(inputs[0], 1.0, 0.0),
                              anchor_plan_origin(inputs[1], 1.0, 0.5)};
    // (Neither anchored -- the origin past the edge, or a heading away from it -- the two would be
    // the same grid planned twice: planned once, below.)
    if (anchored[0] || anchored[1]) {
      // Each grid stops once the other's finished plan is sure to be kept over anything it can
      // still make (Planner::stopped), and on the move -- and at rest, Curb.GridBudgetAtRest --
      // once its work is over its budget against that plan: the robot does not wait seconds for the
      // slower grid. Which grid stops when depends on the threads; the plan kept does not -- a plan
      // over its budget is not kept even where it finished.
      CurbSchedule plans[2];
      GridRace race;
      race.budget =
          grid_budget_share() > 0.0 && (in.on_the_move || in.entry_speed_cm_s > kStopSpeedCmS ||
                                        setting_grid_budget_at_rest.get() != 0);
      const double started = clock_seconds();
      parallel_for(2, [&](int i) {
        Planner p(inputs[i], &race, i, give_up);
        plans[i] = p.run();
        race.publish(i, plans[i]);
      });
      const double wall = 1000.0 * (clock_seconds() - started);
      bool keepable[2];
      for (int i = 0; i < 2; ++i) {
        const CurbSchedule &other = plans[1 - i];
        keepable[i] =
            plans[i].is_valid() && !(race.budget && other.is_valid() &&
                                     over_grid_budget(plans[i].plan_work, other.plan_work));
      }
      const int keep = keepable[0] != keepable[1] ? (keepable[1] ? 1 : 0)
                                                  : (is_better_plan(plans[1], plans[0]) ? 1 : 0);
      CurbSchedule out = std::move(plans[keep]);
      const CurbSchedule &other = plans[1 - keep];
      std::string other_what;
      if (other.summary.starts_with(kGridStoppedPrefix)) {
        other_what = other.summary;
      } else if (!other.is_valid()) {
        other_what = "refused";
      } else {
        other_what = text("%s, %.2f deg, floor %.1f cm/s%s", plan_class_name(other.plan_class),
                          other.planned_max_tilt_deg, other.v_floor,
                          keepable[1 - keep] ? "" : ", over its budget on the move: not kept");
      }
      out.lines.push_back(text("sampled with the edge %s a sample (the other grid: %s; work %lld / "
                               "%lld; both planned in %.0f ms)",
                               keep == 0 ? "on" : "half way past", other_what,
                               static_cast<long long>(out.plan_work),
                               static_cast<long long>(other.plan_work), wall));
      if (out.is_valid()) {
        out.summary += text("; both grids in %.0f ms", wall);
      }
      return out;
    }
  } else if (anchor == 1) {
    PlannerInput anchored = in;
    if (anchor_plan_origin(anchored, 1.0, setting_anchor_phase.get())) {
      Planner p(anchored, nullptr, 0, give_up);
      return p.run();
    }
  }
  Planner p(in, nullptr, 0, give_up);
  return p.run();
}

/**
 * plan_crossing at the seat height In.model.seat has (its seat_fallback not looked at); give_up
 * (where given) stops it once set, its plan then a refusal no one keeps.
 */
static CurbSchedule plan_crossing_at_seat_height(const PlannerInput &in,
                                                 const std::atomic<bool> *give_up) {
  // The rider's seat travel (PlannerInput::seat_reach_share): the seat planned over that share of
  // its forward reach -- the crossing slower where the seat would have gone further -- and over the
  // whole reach where nothing fits the share.
  const ModelSeat &seat = in.model.seat;
  const double share = clamp(in.seat_reach_share, 0.0, 1.0);
  if (share >= 1.0 - 1e-6 || !seat.shifts()) {
    return plan_crossing_on(in, give_up);
  }
  PlannerInput Short = in;
  Short.model.seat.x_range[1] = seat.x_range.x() + share * (seat.x_range.y() - seat.x_range.x());
  // (Curb.PlanForks over 1: the whole reach planned beside the share from the start -- the share's
  // plan, where it is one, kept as before and the other given up; where it is none, the other is
  // already under way.)
  std::atomic<bool> drop_whole{false};
  Task<CurbSchedule> whole_task;
  if (plan_forks() > 1) {
    whole_task = Task<CurbSchedule>::start(
        [&in, &drop_whole]() { return plan_crossing_on(in, &drop_whole); });
  }
  CurbSchedule out = plan_crossing_on(Short, give_up);
  if (give_up && give_up->load(std::memory_order_acquire)) {
    // No longer wanted: neither is.
    if (whole_task.is_valid()) {
      drop_whole.store(true, std::memory_order_release);
      whole_task.wait();
    }
    return out;
  }
  if (out.is_valid()) {
    if (whole_task.is_valid()) {
      drop_whole.store(true, std::memory_order_release);
      whole_task.wait();
    }
    out.lines.push_back(
        text("the seat planned over %.0f%% of its forward reach (to %.1f cm; SeatTravel)",
             100.0 * share, Short.model.seat.x_range.y()));
    return out;
  }
  const std::string why = out.summary;
  out = whole_task.is_valid() ? std::move(whole_task.result()) : plan_crossing_on(in, give_up);
  out.lines.push_back(text("the seat planned over its whole reach: over %.0f%% of it (SeatTravel) "
                           "the crossing did not plan (%s)",
                           100.0 * share, why));
  return out;
}

std::string problem(const PlannerInput &in) {
  const auto numbers = [](auto... values) { return (is_finite(values) && ...); };
  const RobotModel &model = in.model;
  if (count(in.legs) != count(model.legs)) {
    return text("%d legs, and %d in the robot's model", count(in.legs), count(model.legs));
  }
  for (int i = 0; i < count(in.legs); ++i) {
    const ModelLeg &m = model.legs[i];
    const PlannerLeg &p = in.legs[i];
    if (m.kind > LegKind::FIVE_BAR || m.axle > Axle::REAR) {
      return text("leg %s is of no kind, or on no axle, there is", p.name);
    }
    if (!m.four_bar.is_whole()) {
      return text("leg %s's table has lists of different lengths, or heights that do not rise",
                  p.name);
    }
    if (!p.grid.is_whole()) {
      return text("leg %s's grid does not have the cells its size says", p.name);
    }
    if (!numbers(m.y, m.radius_cm, m.contact_width_cm, m.moving_mass_kg, m.zero_pose,
                 m.roll_direction, p.tyre_width_cm, p.preload_cm, p.measured,
                 p.max_crank_rate_rad_s)) {
      return text("leg %s has a number that is none", p.name);
    }
    const double reach = max(max(abs(m.y), length(m.zero_pose)), length(p.measured));
    if (!(m.radius_cm > 0.0) || p.tyre_width_cm < 0.0 || m.contact_width_cm < 0.0 ||
        max(max(m.radius_cm, reach), max(p.tyre_width_cm, m.contact_width_cm)) > kMostRobotCm) {
      return text("leg %s has a wheel that is none, or one %.0f cm away", p.name, reach);
    }
  }
  const ModelSeat &seat = model.seat;
  if (!numbers(model.center_of_mass, model.mass_kg, model.belly_half_extent,
               model.belly_underside_cm) ||
      !numbers(seat.zero_pivot, seat.mechanism_mass_kg, seat.payload_mass_kg, seat.payload_offset,
               seat.height_cm, seat.x_range, seat.max_pitch_rad, seat.shift_speed_cm_s,
               seat.aft_speed_up_cm_s, seat.fore_slow_down_cm_s, seat.shift_accel_cm_s2)) {
    return "the robot's model has a number that is none";
  }
  const Terrain &t = in.terrain;
  if (!numbers(t.near_side.origin, t.near_side.gradient, t.far_side.origin, t.far_side.gradient,
               t.edge_point, t.edge_direction, t.edge_normal, t.approach_angle_deg,
               t.step_height_cm, t.step_height_range_cm, t.far_depth_cm)) {
    return "the terrain has a number that is none";
  }
  if (const double off = distance(in.origin, xy(t.edge_point)); t.valid && off > kMostTravelCm) {
    return text("the curb is %.0f m away", 0.01 * off);
  }
  if (!numbers(in.origin, in.origin_z, in.heading, in.attitude_deg, in.entry_speed_cm_s,
               in.command_delay_seconds, in.margin_acceleration, in.margin_deceleration,
               in.seat_reach_share, in.seat_fallback.height_cm, in.seat_fallback.x_range,
               in.finish.centre_x, in.finish.seat_x)) {
    return "where the robot stands, or how it moves, has a number that is none";
  }
  return {};
}

CurbSchedule plan_crossing(const PlannerInput &in) {
  const ModelSeat &seat = in.model.seat;
  const PlannerInput::SeatFallback &fallback = in.seat_fallback;
  auto said = [](CurbSchedule &s, const ModelSeat &at) {
    s.seat_height_cm = at.height_cm;
    s.seat_x_range = at.x_range;
    return std::move(s);
  };
  if (const std::string wrong = problem(in); !wrong.empty()) {
    CurbSchedule none;
    none.summary = text("not an input to plan from: %s", wrong);
    return said(none, seat);
  }
  if (!fallback.set || !seat.has) {
    CurbSchedule out = plan_crossing_at_seat_height(in, nullptr);
    return said(out, seat);
  }
  // The seat at Model.seat's height (the rider's) first, the fallback's (the crossing's own) after
  // it where no crossing plans at the first (Curb.PlanForks over 1: planned beside it from the
  // start, and given up once the first is made). A plan made is one the crossing may be held to:
  // the planner refuses every plan whose margin from the level-in on is under min_stability_margin,
  // or whose base inclines past max_planned_tilt_deg (Verify), so a refusal is all the fallback is
  // for.
  PlannerInput low = in;
  low.model.seat.height_cm = fallback.height_cm;
  low.model.seat.x_range = fallback.x_range;
  low.seat_fallback = PlannerInput::SeatFallback();
  std::atomic<bool> give_up{false};
  Task<CurbSchedule> low_task;
  if (plan_forks() > 1) {
    low_task = Task<CurbSchedule>::start(
        [&low, &give_up]() { return plan_crossing_at_seat_height(low, &give_up); });
  }
  const double started = clock_seconds();
  CurbSchedule first = plan_crossing_at_seat_height(in, nullptr);
  const double first_ms = 1000.0 * (clock_seconds() - started);
  if (first.is_valid()) {
    if (low_task.is_valid()) {
      give_up.store(true, std::memory_order_release);
      low_task.wait();
    }
    first.lines.push_back(
        text("the seat held at %.1f cm (its reach there %+.1f..%+.1f cm), not the fallback's %.1f",
             seat.height_cm, seat.x_range.x(), seat.x_range.y(), fallback.height_cm));
    return said(first, seat);
  }
  CurbSchedule second = low_task.is_valid() ? std::move(low_task.result())
                                            : plan_crossing_at_seat_height(low, nullptr);
  const std::string why = text("no crossing plans with the seat at %.1f cm", seat.height_cm);
  second.lines.push_back(text("the seat at %.1f cm (its reach there %+.1f..%+.1f cm): refused: %s",
                              seat.height_cm, seat.x_range.x(), seat.x_range.y(), first.summary));
  if (!second.is_valid()) {
    // Refused at both, neither better than the other (is_better_plan ranks refusals alike): the
    // fallback's reason -- the crossing's own height's, as with the seat there from the start --
    // and the first's said after it.
    second.summary += text(" (and %s)", why);
    second.lines.push_back(
        text("the seat: %s; and at the fallback's %.1f cm none either", why, fallback.height_cm));
    return said(second, low.model.seat);
  }
  second.seat_fallback = true;
  second.seat_fallback_why = why;
  second.seat_first_plan_ms = first_ms;
  second.lines.push_back(
      text("the seat held at the fallback's %.1f cm, %s for it: %s (that plan %.0f ms)",
           fallback.height_cm, seat.height_cm > fallback.height_cm ? "lowered" : "raised", why,
           first_ms));
  return said(second, low.model.seat);
}

} // namespace rammp::curb
