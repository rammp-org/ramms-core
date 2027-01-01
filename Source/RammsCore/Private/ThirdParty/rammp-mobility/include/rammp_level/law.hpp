#pragma once

#include "rammp_math/fixed_vector.hpp"
#include "rammp_math/math.hpp"

#include "rammp_level/allocate.hpp"
#include "rammp_level/arbiter.hpp"
#include "rammp_level/loop.hpp"
#include "rammp_level/types.hpp"

/**
 * The level assist's whole per-tick law: one function, Law::step, that a simulator, a robot's own
 * program and the tests all call. THE SHELL is whatever calls it (in Unreal the level assist's
 * component): it only measures (the attitude, each leg's baseline and measured height and reach),
 * passes on what happened (the switch, the mode, a yield, a resume) and carries out what comes back
 * (the legs' offsets, the seat trim, the speed scale, the one-shot action). Units and signs as
 * types.hpp; the pieces are loop.hpp's and allocate.hpp's, the states arbiter.hpp's.
 *
 * WHAT ONE STEP DOES, in this order. State is LawState; "A", "G", "W", "C",
 * "e" as loop.hpp; ref is tuning.level_reference_deg.
 *
 * THE RIDER AND THE BASE. On a robot whose seat tilts (in.seat, with
 * tuning.seat_covers_transients: "the seat runs") the rider's pitch is the
 * base's plus the seat's, and the two are wanted separately: "R" is the
 * RIDER's wanted attitude (state.tilt), "D" the part of its pitch that the
 * seat holds (state.seat_share: the pitch the rider prefers, and what a slope
 * past the legs' reach leaves the base tilted by, taken back out), and the
 * base's is W = R - (D, 0). R is what the tilt policy is about: it, and D,
 * move within its rate and acceleration; the base's W is the one less the
 * other, and may turn faster than either while the seat turns the other way.
 * With no seat that runs, D is 0 and W is R: one wanted attitude, as before.
 *
 * 0. HOUSEKEEPING. dt is clamped to [0, kMaxStepSeconds]. It is the time
 *    between this step's READINGS of the chassis and the last step's (the
 *    attitude, and the speed and turning rate made from where it was): every
 *    filter, gate and rate below is counted on it. Where the readings are
 *    taken at the step that is the time between two steps; where they are
 *    older than the step by a different while each time (a simulator
 *    stepping on its own thread) it is not, and the shell gives the
 *    readings' own (MotionSense). A leg count that
 *    differs from the last step's (the first step included) counts as
 *    cold_reset. The attitude is VALID when in.attitude_valid and
 *    in.attitude_deg, every number of every leg (its XY, heights, travel,
 *    rate, radius, clearance, carry share) and every number of every clearance point are
 *    finite: one that is not would reach the terrain estimate through the
 *    plane fit and stay in it. (With a leg that is not a number nothing is
 *    allocated: an open-loop ramp holds its offsets, an adopt keeps none,
 *    until the legs read again.)
 *
 * 0a. CARRIED LEGS HELD CLEAR, where in.stance_centre (a plant that judges
 *    who stands by where the weight is) and not support_given. The
 *    correction is a plane, and every leg is given it: a carried leg then
 *    keeps, over the ground the standing legs make, the clearance its
 *    baseline has over the flat ground the STANCE rests on (stance_ground_z).
 *    That is right for a slope, and wrong when the stance itself is made to
 *    lean under a levelled robot: the legs it stands on jogged up or down.
 *    The plane that takes that lean back out lets a carried leg down by the
 *    lean times its distance, the wheels are set on the ground with the
 *    robot's weight nowhere near them, every leg counts as standing while
 *    the stance changes hands, and the legs on their way out (jogged to the
 *    end of their travel) cut the whole correction to what they can follow.
 *    So each leg has held_cm (0 or more): how far it is held above where its
 *    baseline and the plane would have it, and everything below works on the
 *    legs AS HELD (each base_z with its held_cm added; stance_ground_z worked
 *    out again from in.stance_centre_xy when any is held); last_dz and the
 *    allocation are over those, and Outputs::dz is last_dz + held_cm. On a
 *    step that takes time, with the last step Active, the switch on, the
 *    mode allowed, no yield, no resume and the stance not being changed
 *    (a drive mode's ramp sets its own legs down, and is not held off):
 *    support_mask as the last step left it says who stands as held; each
 *    leg's kept_cm goes with its own baseline (a leg lowered by its own
 *    command comes down); a leg that stands, or has no baseline, keeps its
 *    held_cm and its kept_cm is its clearance as held; a carried leg's held_cm
 *    is what its clearance by its baseline alone is short of kept_cm, less
 *    kHeldSlackCm, 0 when it is not short, and no more than its travel lets
 *    it be held with the offset it last had. So a carried leg loses no
 *    clearance to a stance ground that rises under it and gets none back it
 *    did not have, and a jog taken back leaves nothing held. While the
 *    stance is being changed held_cm stands and kept_cm is taken afresh
 *    after. Whenever a leg's held_cm changes its last_dz changes by as much
 *    the other way: what the leg carries over its own baseline stays, and
 *    the legs' rate (step g2) is counted on what it is really asked to move.
 *    Once the robot is no longer levelling (the switch off, a mode to
 *    release for, Releasing, Faulted) every held_cm is 0 from that step, and
 *    the legs go from where they were held to where the plane has them as
 *    any lifted leg is let down, which a release waits for; in Holding
 *    held_cm stands; with no offsets (and wherever the correction is zeroed:
 *    START_FROM_ATTITUDE, Fold, Clear) it is 0.
 *
 * 1. SENSING, when valid: A = Attitude.tick(in.attitude_deg, dt,
 *    attitude_filter_seconds); c = measured_correction(Legs);
 *    S = ground.tick(A + c, in.speed_cm_s, ground.tuning.break_deg /
 *    standing_span_cm(Legs), baseline_turn_deg(Legs, the baselines of the last
 *    step that took time), dt, in.yaw_rate_deg_per_sec): the ground as far as it can have turned
 *    (GroundGate); G = terrain.tick(S - c, c, dt, terrain_filter_seconds),
 *    the low-pass of S -- but for what a baseline that moved turned the
 *    stance's own lean by, which is known exactly. The lean is the plane of
 *    stance_ground_z under the legs that stand (fit_plane; none on a robot
 *    whose stances stand level in its own frame). On a step that takes
 *    time, with the last step Active, the stance not being changed, the
 *    lean known at the last such step too (and the estimates not seeded
 *    afresh since: COLD_RESUME) and a leg's base_z other than at the last
 *    step that took time, G and the seat's low-pass are first moved by the
 *    lean's change whole, the other way: a jogged leg is then answered on
 *    the step it moves, not a filter's time behind. loss_seconds = 0. When not: all hold and
 *    loss_seconds += dt. When valid the seat hears the same reading through
 *    its own low-pass: seat_ground.tick(S, dt, seat_filter_seconds). The LOOP's
 *    attitude, "A'" below, is S - c: the
 *    attitude less what only the body can have done to it (a knock, braking,
 *    a rock onto a leg set down). It is A whenever the gate lets the reading
 *    through, which is always but in those. The rest at standstill, the seat
 *    trim, the divergence watch, the speed cap's error and everything
 *    reported go on reading A itself. Legs here are in.legs through support_mask, going on
 *    from the support set kept in the state (which this does not move on),
 *    and discount_late_legs with the offsets last given (last_dz, as the last
 *    step left it; zero while there are none);
 *    or, with support_given, as given with carry_share 1 for a leg that
 *    stands and 0 for one that does not: measured_correction is the plane of
 *    the legs that carry the robot.
 *
 * 2. THE ARBITER. Arbiter::tick with In's enable, Mode, yield, resume,
 *    resume_has_plane, stance_changing, cold_reset (or step 0's), the validity above,
 *    correction_zero = |C| < kReleaseDoneDeg and |Ride| < kReleaseDoneCm and
 *    |seat trim| < kReleaseDoneDeg and the offsets not held back behind the
 *    allocation (g2 below) (all as the last step left them), and
 *    diverged = divergence.has_diverged(). Its action is applied at once:
 *
 *    START_FROM_ATTITUDE  C = 0, loop.reset, Ride = 0, last_dz = 0; the seat's
 *                       trim := in.seat_trim_on_deg (what the seat carries as an
 *                       offset now: 0 from Off; a trim taken back out of the
 *                       seat's command at a hand-back, or left on it by a
 *                       take-over nobody announced, otherwise); then as
 *                       COLD_RESUME.
 *    COLD_RESUME         when valid, the filters are seeded from this step's
 *                       readings (A := in.attitude_deg, S := G := seat_ground :=
 *                       A + measured_correction(Legs)); W := A at rest, by
 *                       D := the seat's trim as it stands and R := A + (D, 0),
 *                       both at rest: the rider is wanted where they are, and
 *                       what the seat carries is walked from there;
 *                       loop.start_from(C, W, G); Quiet and
 *                       Divergence reset; the support memory cleared;
 *                       saturated, rate_limited, release_open false. C, Ride
 *                       and the seat trim stay as they are, so nothing steps.
 *                       With no attitude ever read (a plane adopted blind) W
 *                       is the reference and the loop is reset; the resume
 *                       that follows the first reading sets them.
 *    ADOPT              C := in.resume_plane_deg, Ride = 0, the seat's trim :=
 *                       in.seat_trim_on_deg (a fold came before, on the same step
 *                       even: 0 where its trim stayed in the seat's own command
 *                       for a taker that has commanded the seat since; the trim
 *                       itself where the shell took it back out of a command
 *                       nobody has written) and D with it; then as
 *                       COLD_RESUME;
 *                       last_dz := allocate(Legs, Points, C, Tuning, 0, 0).dz.
 *                       in.legs must be the legs AFTER the shell's rebase, so
 *                       that these are the offsets already on the motors --
 *                       or, where the shell could not leave exactly those on
 *                       every leg, last_dz := in.resume_dz, the ones it did
 *                       leave: the next steps then bring them to the
 *                       allocation's within the legs' rate (g2), and nothing
 *                       steps. (This step's sensing takes in.resume_dz for the
 *                       offsets last given, and no support memory.)
 *                       (The plan words this "C and I are set to the plane";
 *                       the integral here is the plane less the feed-forward,
 *                       which is what makes the next C_raw the plane.)
 *    FOLD               C = 0, loop.reset, Ride = 0, last_dz = 0: the shell
 *                       has put (or now puts) the legs' offsets into the
 *                       baselines, and nothing moves. The seat's trim and D
 *                       are zero here too, though the shell leaves the trim
 *                       ON the seat (whoever takes the legs has not taken the
 *                       seat): the law holds none while it stands by, and
 *                       goes on from what the seat still carries when it
 *                       starts again (in.seat_trim_on_deg). The speed scale
 *                       is 1 again at once: the drive is let go the moment
 *                       something takes the legs, and what the law shows and
 *                       next asks goes on from what the drive has.
 *    CLEAR              the same zeroing; this step's outputs are exact zeros
 *                       and write is true.
 *    BEGIN_RELEASE       release_seconds = 0, release_open = false, Quiet reset.
 *    FREEZE, NONE       nothing.
 *
 * 3. THE STATE'S WORK.
 *
 *    CLEARANCE, first, wherever the legs are allocated over (Active,
 *    Releasing, Faulted not yet latched), once Support (a, below) has said
 *    who stands and an adopted plane has been allocated as the plant left it:
 *    each leg the stance carries off the ground is given ground_rise_cm, how
 *    far the ground under it is taken to lie above where its stance's
 *    clearance has it, and the allocation, the goal and the slew below count
 *    its clearance less by that (Allocate's constraint for a lifted leg; so
 *    the ride height is raised for it where there is an allowance, the
 *    correction is cut where that is not enough -- the base then takes the
 *    slope, as with no levelling -- and the status says a raised wheel would
 *    come too near the ground). It is the sum of
 *     - with clear.tuning.sag: what the joints' sag lets the chassis down by
 *       there -- the plane fit_plane puts through sag_cm of the legs that stand,
 *       at the leg, less the leg's own sag_cm; not under 0;
 *     - Clear's two (Clearance, ticked here on the legs so far, with the
 *       ground as the gate lets it be read -- known as the speed cap's
 *       seen_rate_known has it -- in.forward_cm_s, in.yaw_rate_deg_per_sec,
 *       ground.tuning.break_deg, C and Ride as the last step left them, and
 *       "a stance is moving" as step 1 found): the part of a break where the
 *       grade steepens that has yet to pass under the robot, times how far the
 *       leg is carried ahead of the standing legs; and what a carried wheel
 *       that BEARS (LegReach::load_n) has shown the ground to be higher by.
 *    Clear is reset wherever the correction is zeroed or taken up afresh
 *    (START_FROM_ATTITUDE, COLD_RESUME, Adopt, Fold, Clear) and holds in Holding.
 *    It is ticked at rest too: a carried wheel that comes to bear under a
 *    resting robot moves the goal (c, below) wherever giving correction back
 *    can lift it, and that ends the rest. While one bears the speed cap asks
 *    for its slowest (SpeedCapInputs::carried_bears).
 *
 *    ACTIVE, and RELEASING while valid and not release_open (closed loop):
 *    0. On the first such step after an open-loop one (a release taken back
 *       part way through its ramp; a release that lost its attitude and has
 *       it again): W := A' at rest (D and R as a resume sets them) and
 *       loop.start_from(C, W, G), as a resume,
 *       and W starts moving on the next step. The loop was not consulted
 *       during the ramp, and its integral from before would ask again for
 *       what was ramped out. Active also clears release_open.
 *    a. Support: a copy of the legs goes through support_mask with the
 *       remembered mask (kept for the next step) -- unless in.support_given,
 *       when the legs' own support and baseline_clearance_cm are used as given.
 *    b. Goal: Active, wanted_tilt_goal_with_limit(G, Legs, Points, Tuning), which
 *       also says how much of the correction that would hold the reference
 *       the legs must leave, and why: falls_short is set once that is over
 *       kAtReachOnDeg and until it is back under kAtReachOffDeg. Releasing, G
 *       itself: the attitude of the baseline stance on this ground. That is
 *       the BASE's goal. The seat's share has one too: Active with a seat
 *       that runs, DGoal = clamp(in.seat_preference_deg - (Goal.x() - ref.x()),
 *       the seat's room) -- the pitch the rider prefers, less what the legs
 *       must leave the base tilted by -- and 0 otherwise (a release gives the
 *       seat back with the base). The seat's room is in.seat_trim_low_deg ..
 *       in.seat_trim_high_deg within +-seat_trim_max_deg. The RIDER's goal is
 *       Goal + (DGoal, 0): on the reference with their preference, but for
 *       what neither the legs nor the seat can take out.
 *    c. Active only: quiet.tick(in.speed_cm_s, |A - W|, in.stick,
 *       R and D near their goals, the seat's trim not held back by its rate,
 *       and the baselines standing still, dt). While
 *       quiet, d to h are skipped: W, the integral, C and Ride hold, dz =
 *       last_dz and write is false. The same on a step with dt 0.
 *       Nor is there a rest while an offset is still on its way to the
 *       allocation's (g2: a lifted leg being let down at its own pace would
 *       be left where the rest found it).
 *       The baselines stand still unless in.stance_changing, or a leg's
 *       base_z is more than kBaselineStillCm from where it was last found
 *       still (it is then taken as found, for every leg that has a
 *       baseline; one that has none, has_baseline false, is not looked at
 *       and keeps its place): a stance being
 *       ramped under a resting base would carry it off level with nothing
 *       written, so there is no rest while one moves, and one that moves
 *       ends a rest.
 *    d. R = tilt.tick(the rider's goal, dt, tilt_rate_deg_per_sec,
 *       tilt_accel_deg_per_sec2) and D = seat_share.tick(DGoal, the same), and
 *       W = R - (D, 0) --
 *       but on a step whose action set W (START_FROM_ATTITUDE, COLD_RESUME,
 *       Adopt), when W stays where it was put and starts moving on the next
 *       step: this step's C_raw is then exactly the correction already
 *       applied, and the offsets do not move at all. And but while
 *       in.stance_changing, when both are braked (tilt.brake,
 *       seat_share.brake, tilt_accel_deg_per_sec2): W
 *       comes to rest where it can and waits. A drive mode's stance change
 *       rocks the base onto other wheels by itself; walked on top of that,
 *       the rider is turned by both at once, and the base stalls against the
 *       rock and then catches up faster than the tilt policy allows. The
 *       loop goes on holding the base at W meanwhile (levelling, or a release
 *       not yet begun to walk), and the walk goes on once the stance has
 *       arrived. (A START waits for the stance too: the arbiter's rule.)
 *    e. C_raw = loop.tick(A', W, G, dt, integrate, saturated, Tuning, Trim), with
 *       integrate = Active (never in Releasing) and at least
 *       kMinSupportForIntegral support legs and not rate_limited; saturated
 *       and rate_limited as the last step left them. Trim, the integral's own
 *       deadband, is kRestTrimDeadbandDeg while Active with the chassis under
 *       kQuietSpeedCmS, the stick still, tilt.is_near(Goal) and the baselines
 *       standing still (all that is left before a rest is the settle time),
 *       and the loop's own otherwise: what a walk or a knock wound into the
 *       integral is trimmed out before the rest is declared, where it would
 *       otherwise leave the base resting on the deadband's edge. Then the per-axis
 *       limit: Asked = clamp_axes(C_raw, max_correction_deg), and
 *       axis_limited = an axis of C_raw is more than kAxisLimitSlackDeg past
 *       its limit.
 *    f. Slewed = slew_correction(Legs, C, Asked, dt,
 *       max_correction_rate_deg_per_sec, Tuning, rate_use, rate_limited, Above),
 *       Above being, for a leg held clear (0a), how far its last_dz stands
 *       over where C and Ride have it, and 0 for every other leg.
 *    g. Alloc = allocate(Legs, Points, Slewed, Tuning, Ride,
 *       ride_height_rate_cm_per_sec dt); Ride = alloc.height_cm; C := Slewed;
 *       saturated = alloc.fraction < 1, and then C := alloc.applied_deg and
 *       loop.back_calculate(Slewed, alloc.applied_deg): the base takes the
 *       rest, and W's goal has already been easing W towards that tilt.
 *    g2. The last word on how fast the offsets move: they go from last_dz
 *       towards alloc.dz as a whole. The slew cannot see the height term
 *       (the support legs' mean, which jumps when the support set changes)
 *       nor a fall of the allocation's share from one step to the next; this
 *       does, in two parts. First the step's COMMON HEIGHT, the mean of
 *       alloc.dz - last_dz over the support legs (over every leg when none
 *       stands): zero while the same legs stand, and otherwise a change of
 *       ride height, so it is given to every leg alike at no more than
 *       ride_height_rate_cm_per_sec, a speed (height_rate_cm_s) that is picked up
 *       and lost over kRideHeightRampSeconds and never more than can still
 *       stop on what is left (TiltTarget's rule, in one dimension); all of
 *       it at once for a rate of 0 or less, and whatever of it would be left
 *       for the next step once that is under kHeightHairCm. Legs quick enough to make the
 *       whole of it in one frame would all be told it at once, and legs
 *       that do not answer alike pitch the base with it. Then what is left
 *       goes by the largest share (1 at most) that
 *       keeps every leg that COUNTS within leg_rate_fraction of its max_rate_cm_s
 *       over dt (legs with no rate do not count; no limit for
 *       leg_rate_fraction <= 0). The legs that count are the support legs and
 *       a lifted leg being brought up; a lifted leg being let DOWN does not
 *       (slew_correction's rule, and its reason: such a leg must not hold the
 *       legs that carry the robot to its pace) and is instead given at most
 *       leg_rate_fraction of its own rate, on its own, catching the plane up
 *       over the next steps.
 *       (A leg's move, for that share, is what it is really asked to move:
 *       its offset as the allocation has it, less the common height held
 *       back, kept within its travel as the last line below keeps it. A leg
 *       stopped at the end of its travel is asked nothing by a height that
 *       is held back; counted as moving by all of it -- clear.tuning.
 *       real_moves off, as it was -- it cuts every leg's step, and the ride
 *       height's with them, to a crawl.)
 *       When the common height or the share holds the offsets back,
 *       rate_limited is set, rate_use takes the leg-rate use the whole step
 *       asked of the legs that count, and C and Ride stay the allocation's:
 *       the offsets catch them up over the next steps. A lifted leg on its
 *       own pace does not set rate_limited (the legs that level the base are
 *       not outrun, and the integral goes on trimming), but it does count as
 *       an offset not yet arrived: a release is not done, and no rest is
 *       declared, until it is.
 *       dz = last_dz = the result; write is true.
 *    h. Active: divergence.tick(|A - W|, A, measured_correction(Legs),
 *       alloc.fraction >= 1, dt) (not while quiet). Releasing: release_seconds += dt
 *       (not while in.stance_changing keeps the walk waiting), and release_open becomes
 *       true once R is near G and D near 0, or release_seconds > kReleaseMaxSeconds:
 *       what is left of C is then the integral's trim, which no ground
 *       explains, and it is ramped out open loop.
 *
 *    RELEASING otherwise (open loop), and FAULTED not yet latched:
 *       Support as a. On the first such step Ramp (an TiltTarget) is reset
 *       to C, at rest; then Path = ramp.tick(zero, dt, tilt_rate_deg_per_sec,
 *       tilt_accel_deg_per_sec2) and C = slew_correction(Legs, C, Path, dt, no
 *       plane rate, Tuning, ...): the correction goes out within the tilt
 *       policy's rate and acceleration, starting and stopping gently, the
 *       loop not consulted. Allocate as g (no back-calculation, and C is not
 *       cut to the share that fits), then g2; write true. D goes on to 0 on
 *       the tilt policy (seat_share.tick), and W := A at rest when valid
 *       (R := A + (D, 0)), so the error reads zero. With dt 0, or legs that are not
 *       numbers, the offsets hold. Outputs::open_loop says a step was one
 *       of these.
 *
 *    HOLDING: dz = last_dz, write false; nothing else moves. (Held for longer
 *    than measurement_loss_seconds and kLostTravelCm of travel, the correction
 *    is for other ground than the robot stands on: the arbiter is told Release,
 *    and it goes out open loop.)
 *
 *    OFF, YIELDED, SUSPENDED, FAULTED latched: dz all zero; write false but
 *    on a step whose action was Clear.
 *
 * 4. SEAT TRIM (SeatTrim): the share D, plus a COVER of what the base's pitch
 *    is off its wanted by while the legs catch the ground up. The cover runs
 *    with a seat that runs, a valid attitude and the loop closed (Active, and
 *    a release still being walked), and answers
 *
 *      Answer = seat_ground.x() - c.x() - W.x()  -  (C.x() - C.x() before this step)
 *               + ground_ahead (seat_ground.x() - seat_ground.x() before this step)
 *
 *    where c is measured_correction (step 1) and the two steps are left out
 *    on a step with dt 0 or whose action set W. In words: where the base's
 *    pitch will be, against where it is wanted, when the seat's command lands
 *    a command interval from now. The first three terms are the error as the
 *    loop steers by it (A' - W: the ground as the gate lets it be read, so a
 *    knock or a braking pitch is not answered), heard through the seat's own
 *    low-pass. The next is what the legs were told to add to their plane this
 *    step, which they will have done by then: without it the seat answers
 *    again what the legs have just been sent after, and a knock on a robot on
 *    the move (which passes the gate as ground) is answered twice over. (While W is
 *    walked the legs' step is the walk's, so the seat stands still through a
 *    walk and the rider follows their wanted attitude a command interval
 *    late, as the base follows its own.) The last,
 *    off unless SeatTrim::cover.ground_ahead says, takes the ground to go on
 *    turning as it did this step (SeatCoverTuning says what that buys and
 *    costs). The trim is then SeatTrim's: D less deadband(Answer), within the
 *    seat's room, at no more than seat_trim_rate_deg_per_sec.
 *    With no cover (open loop, no attitude, a seat that does not run) the trim
 *    is D alone, which is on its way to 0. In Holding it holds, and it holds
 *    while quiet, when nothing is written; with no offsets the law's is 0
 *    (what the seat may still carry meanwhile is the shell's to keep, and is
 *    given back as in.seat_trim_on_deg). (A
 *    release therefore takes the trim out too, and waits for it.)
 *
 * 5. SPEED SCALE. In Active, Releasing and Faulted not yet latched:
 *    speed_scale.tick (SpeedScale) with the error |A - W|, past_reach as the
 *    status below, in.speed_cm_s, in.asked_speed_cm_s (what the stick asks of the
 *    drive), in.yaw_rate_deg_per_sec, and, once the terrain estimate is seeded and
 *    the legs are numbers: the slope inclination(G); the standing legs' span
 *    standing_span_cm(Legs); the ground's turning rate (G less the G the last
 *    step left, over dt), known only on a step that takes time with a valid
 *    attitude, whose action did not seed the estimate afresh, and on which no
 *    baseline is moving (a stance being changed turns G with the ground
 *    standing still); and what the legs can turn the correction at, the
 *    lesser of plane_rate_deg_per_sec along G and along that turning rate (of
 *    those that are not 0). Nothing in it is how much reach is left: a robot
 *    standing, or driving steadily, at a limit is not slowed for it. In
 *    Holding it holds, until measurement_loss_seconds: from there on, and in a
 *    release for a lost attitude, it goes to its floor. Elsewhere
 *    speed_scale.relax.
 *
 * 6. OUTPUTS and the status, the first that applies: Faulted -> Diverged; Holding -> ATTITUDE_LOST
 *    once loss_seconds >= measurement_loss_seconds, else Holding; Off -> OFF; Yielded -> YIELDED;
 *    Suspended -> Waiting; Releasing -> RELEASING; then, Active: inclination(A - ref) >
 *    fault_tilt_deg -> TILT_FAULT; the legs stopped (Fraction < 1 or axis_limited) and
 *    inclination(A - ref) > max_tilt_deg -> PAST_REACH; at reach -> AT_REACH; quiet -> Settled;
 *    else Levelling. "At reach" is falls_short, Fraction < 1 or axis_limited: the correction that
 *    would hold the reference cannot all be given. It is said for as long as that is so -- a
 *    correction that RESTS on a limit, the wanted tilt having taken the excess, is at reach still:
 *    the base is held off the reference, and the rider is owed why. reach_limit names what stops
 *    it: the allocation's own limit where its share is under 1, else the goal's (step b), else the
 *    per-axis limit, else whatever the allocation found nearest. reach_left (level.reach) and
 *    min_margin_cm are of the nearest limit of any kind (Allocation).
 *
 * The rest follows from the pieces:
 *  - ENABLE is bumpless: on the first Active step W is the attitude as
 *    found and C_raw = Kff c_meas = 0, so the first offsets are exactly zero;
 *    from the next step W walks to level on the tilt policy.
 *  - DISABLE ends exactly on the baseline: the release takes C under the
 *    ReleaseDone thresholds, then Clear writes exact zeros and the state is
 *    Off (claim false: the shell lets the motors go).
 *  - FOLD THEN ADOPT is motionless: neither changes what the motors are
 *    told, only how it is split between baseline and offset.
 *  - A step with dt 0 is allowed at any time (a yield or a resume carried out
 *    in the middle of a frame): the arbiter and its action run, nothing else
 *    advances.
 */
namespace rammp::level {
/** What one step is told. Nothing here is kept between steps. */
struct Inputs {
  /** The levelled legs, the same ones in the same order every step.
   *  support and baseline_clearance_cm are ignored unless support_given.
   *  With more than kMaxLegs, or more than kMaxPoints points, there is no
   *  levelling: the step is as with no legs and enable off, and stays off. */
  std::span<const LegReach> legs;
  /** The underside points to keep clear; may be empty. */
  std::span<const ClearancePoint> points;
  /** The chassis' attitude as read (deg; X pitch nose up, Y roll +Y up),
   *  unfiltered, and whether it was read at all: false until said, and to be
   *  said false once the sensor's last new reading is older than it should be
   *  (a reading that stands still is not told from a robot that does). */
  Vec2 attitude_deg = Vec2{};
  bool attitude_valid = false;
  /** The chassis' speed over the ground as measured (cm/s, 0 or more):
   *  for the rest at standstill, for how far the ground can have
   *  turned (the distance travelled, and how hard the base is being
   *  braked or driven off: GroundGate), and for the speed cap (how
   *  far it is from what the stick asks, asked_speed_cm_s). Made from the
   *  readings of where the chassis was, on the time between them
   *  (MotionSense), not the time between two steps. Whether the
   *  rider's stick is off centre: for the rest. */
  Real speed_cm_s = 0.0;
  bool stick = false;
  /** The speed the rider's stick asks of whoever drives, before any
   *  request to go slower (cm/s, 0 or more); negative where the drive
   *  cannot say. For the speed cap (SpeedCapInputs::asked_speed_cm_s). */
  Real asked_speed_cm_s = -1.0;
  /** How fast the chassis is turning about the vertical as measured
   *  (deg/s; the sign does not matter). A robot turning on a slope sees
   *  the ground turn in its own frame, pitch into roll, by the slope
   *  times this, with no distance travelled: the ground gate allows the
   *  reading that much more (GroundGate). 0 where it is not measured. */
  Real yaw_rate_deg_per_sec = 0.0;
  /** How fast the chassis moves along its own forward axis as measured
   *  (cm/s, signed: negative backing), and whether it is measured at all.
   *  Which way the robot is going over the ground: for what lies ahead
   *  of the legs it stands on (Clearance). Not known: no ground is
   *  taken to lie ahead. */
  Real forward_cm_s = 0.0;
  bool forward_known = false;
  /** The stance is being changed under the legs (a drive mode switch in
   *  progress): no rest meanwhile, whether or not a baseline has moved
   *  yet; no start from nothing; and the wanted attitude waits where it
   *  is. */
  bool stance_changing = false;
  /** The robot has a seat whose tilt can take a trim now. */
  bool seat = false;
  /** With seat (and tuning.seat_covers_transients): the pitch the rider
   *  prefers over the reference (deg, nose up), to be held in the seat
   *  over a base that stays on the reference. On a robot whose seat
   *  cannot hold it, leave 0 and put the preference in
   *  tuning.level_reference_deg (split_preference does both). */
  Real seat_preference_deg = 0.0;
  /** With seat: how far the seat can be trimmed from where the rider
   *  has it (deg): down to Low (0 or less), up to High (0 or more). The
   *  trim is kept within these and within tuning.seat_trim_max_deg. */
  Real seat_trim_low_deg = -1.0e6;
  Real seat_trim_high_deg = 1.0e6;
  /** The trim the seat carries now as an offset over its own command
   *  (deg, nose up), as the plant reads it back. Read only on a step that
   *  starts levelling from nothing or adopts a hand-back's plane
   *  (START_FROM_ATTITUDE, Adopt): the law's own trim is then set to it, so
   *  that a trim left on the seat by whatever came before (a fold taken
   *  back out of the seat's command at a hand-back, a take-over nobody
   *  announced) is gone on from and not stepped off or added to. 0 where
   *  the seat carries none. */
  Real seat_trim_on_deg = 0.0;
  /** Take the legs' support and baseline_clearance_cm as given instead of
   *  working them out (a plant that knows better; a test's wrong set). */
  bool support_given = false;
  /** The legs' stance_ground_z was worked out from where the robot's
   *  weight is (stance_ground), and this is where: the centre of mass on
   *  the chassis (cm), and each leg's half track where it is a pair
   *  (empty: none is). The law then holds a carried leg clear of a
   *  stance ground that rises under it (LawState::held_cm) and works that
   *  ground out again with the leg where it is held. False: no leg is
   *  held, and stance_ground_z is taken as given. */
  bool stance_centre = false;
  Vec2 stance_centre_xy = Vec2{};
  std::span<const Real> stance_pair_half_track_cm;

  /** The switch, as a level: true while level.assist is On. */
  bool enable = false;
  /** The active drive mode's kind. Taken for as long as a taker that
   *  was yielded to holds the legs. */
  Mode mode = Mode::ALLOWED;
  /** Once: a taker has called YieldTo. The legs' offsets (the last
   *  outputs' dz) are, or are now to be, folded into the baselines; the
   *  seat's trim stays on the seat (seat_trim_on_deg). */
  bool yield = false;
  /** Once: the taker has called ResumeFrom. With resume_has_plane the
   *  plant has taken resume_plane_deg (deg, a correction plane) back out
   *  of the baselines, which Legs already show. */
  bool resume = false;
  bool resume_has_plane = false;
  Vec2 resume_plane_deg = Vec2{};
  /** With resume_has_plane: the offset the plant left on each leg (cm,
   *  positive retracts; the legs' order), where it could not leave
   *  exactly the allocation's for resume_plane_deg (a leg at the end of
   *  its travel). Empty, or not the legs' length: the allocation's. */
  std::span<const Real> resume_dz;
  /** Once: time ran backwards or the robot was moved by hand. */
  bool cold_reset = false;
};

/** What one step gives back. */
struct Outputs {
  /** Each leg's height offset (cm, positive retracts), the legs' order
   *  and length. Always what the motors should now carry on top of their
   *  baselines, written or not. */
  LegValues dz;
  /** The shell should write dz and the seat trim this step. False while
   *  nothing changes (at rest, Holding, no offsets): nothing is then
   *  pushed and the servos hold. */
  bool write = false;
  /** The motors should be claimed (Arbiter::wants_claim). */
  bool claim = false;

  State state = State::OFF;
  Status status = Status::OFF;
  /** What the shell must do this step, and whether a Fold is for a
   *  take-over nobody announced (fold or zero, motor by motor). */
  Action action = Action::NONE;
  bool unexpected = false;

  /** The filtered attitude A, the terrain estimate G, the wanted
   *  attitude W (all deg). */
  Vec2 attitude_deg = Vec2{};
  Vec2 ground_deg = Vec2{};
  Vec2 wanted_deg = Vec2{};
  /** The correction plane C the legs carry (deg), after the slew and
   *  any scaling back at reach. (While rate_limited the offsets may be
   *  a step or two behind it: step g2.) */
  Vec2 applied_deg = Vec2{};
  /** The ride-height shift (cm, positive raises the chassis). */
  Real ride_cm = 0.0;
  /** The seat trim (deg, positive nose up against the chassis), and the
   *  part of it that is the rider's wanted pitch held in the seat (the
   *  share: the preference, and a slope past the legs' reach taken
   *  back out); the rest is the cover of what the base is behind by. */
  Real seat_trim_deg = 0.0;
  Real seat_share_deg = 0.0;
  /** The attitude the RIDER is wanted at (deg): W with the seat's share
   *  added to its pitch. W itself on a robot with no seat. This is what
   *  moves within the tilt policy. */
  Vec2 rider_wanted_deg = Vec2{};
  /** The drive-speed scale (min_speed_scale..1): the share of the speed
   *  the rider asks that the drive should give (SpeedScale). */
  Real speed_scale = 1.0;

  /** inclination(A) (deg): the base's total tilt; level.tilt. */
  Real tilt_deg = 0.0;
  /** |A - W| (deg, Euclidean). */
  Real error_deg = 0.0;
  /** The last allocation's share, and its reach left and room: of
   *  whatever is nearest stopping the correction, a leg's travel or not
   *  (Allocation); level.reach is reach_left. 1, 1 and kNoTravelMarginCm
   *  with no offsets. */
  Real fraction = 1.0;
  Real reach_left = 1.0;
  Real min_margin_cm = kNoTravelMarginCm;
  int limiting_leg = kNone;
  int limiting_point = kNone;
  /** While at reach (the status AT_REACH or PAST_REACH): what stops the
   *  correction. None otherwise. */
  ReachLimit reach_limit = ReachLimit::NONE;
  /** The attitude the loop steered by this step (deg): A less what only
   *  the body can have done (GroundGate); A itself outside a knock. */
  Vec2 loop_attitude_deg = Vec2{};
  /** The legs' rate use this step (the slew's, or the offsets' own if
   *  larger; before any cut, so it can pass 1) and whether a rate cut
   *  the step. */
  Real rate_use = 0.0;
  bool rate_limited = false;
  /** At rest. */
  bool quiet = false;
  /** The correction is being ramped out open loop (a release's last
   *  part, a release with no attitude, a fault): W is then the measured
   *  attitude, not a target moved on the tilt policy. */
  bool open_loop = false;
  /** The most correction per axis the robot may carry at the speed it
   *  has (deg; CarryLimit, within the tuning's own limits as the law
   *  counts them), and whether that is less than those limits on either
   *  axis: the correction is then held back for the speed, which is not
   *  being at reach. As the last Active step left them. */
  Vec2 carry_deg = Vec2{};
  bool eased = false;
  /** The plane the legs' joints make of their baselines by what they
   *  stand off their commands by under the load (deg; step 1). */
  Vec2 sag_deg = Vec2{};
  /** Carried wheels kept off the ground (step 3's CLEARANCE): a wheel the
   *  stance carries bears on the ground now; and how much steeper than
   *  the ground under the standing legs the ground ahead of them is
   *  taken to be (deg; 0 outside a break where the grade steepens). */
  bool carried_bears = false;
  Real ahead_deg = 0.0;
};

/** Everything the law keeps between steps. Default-constructed is Off. */
struct LawState {
  Arbiter arbiter;
  AttitudeFilter attitude;
  GroundGate ground;
  TerrainEstimate terrain;
  /** The ground as the gate lets it be read, low-passed for the seat
   *  (tuning.seat_filter_seconds): what its cover goes by. */
  AttitudeFilter seat_ground;
  /** The RIDER's wanted attitude: what moves within the tilt policy.
   *  The base's, W, is this less the seat's share of its pitch. */
  TiltTarget tilt;
  /** The part of the rider's wanted pitch the seat holds (deg, in X; Y
   *  is not used), moved within the tilt policy too. */
  TiltTarget seat_share;
  LevelLoop loop;
  SeatTrim seat_trim;
  SpeedScale speed_scale;
  Quiet quiet;
  Divergence divergence;
  /** How much correction the robot may carry at the speed it has. */
  CarryLimit carry;
  /** What the ground is taken to do under the wheels the stance carries. */
  Clearance clear;
  /** The limits it left, and whether they are under the tuning's; and
   *  the tilt that leaves in the base on top of what the legs' own reach
   *  does (deg: where the base is wanted, less where it would be with
   *  only the legs' limits). */
  Vec2 carry_deg = Vec2{};
  bool eased = false;
  Vec2 eased_deg = Vec2{};
  /** What each leg's joint stands off its command by (cm, positive: the
   *  wheel higher than told), low-passed (kSagFilterSeconds). Empty: none
   *  read yet. And the plane a release took those for when it began
   *  (deg), once it has. */
  LegValues sag_cm;
  /** How long no baseline has moved (s): sag_cm is read once that is
   *  kSagStillSeconds. */
  Real stance_still_seconds = 0.0;
  Vec2 release_sag_deg = Vec2{};
  bool release_sag = false;

  /** C: the slewed correction plane (deg). */
  Vec2 correction_deg = Vec2{};
  /** The ride-height shift (cm, positive raises the chassis). */
  Real ride_cm = 0.0;
  /** How fast the offsets' common height is catching the allocation's
   *  up (cm/s; step g2), 0 when it has. */
  Real height_rate_cm_s = 0.0;
  /** The last offsets given, for the steps that hold them: over the
   *  baselines AS HELD (each leg's baseline with its held_cm). What the
   *  motors carry over their own baselines is these with held_cm added
   *  (Outputs::dz; true_offsets). */
  LegValues last_dz;
  /** CARRIED LEGS HELD CLEAR. How far each leg is held above where its
   *  baseline and the plane would have it (cm, 0 or more), the clearance
   *  each is kept at (cm; empty: to be taken afresh), and each baseline
   *  as it last read (cm). See the law's step 0a. */
  LegValues held_cm;
  LegValues kept_cm;
  LegValues held_base_z;
  /** How the stance leaned on the flat at the last step that took time
   *  (deg: the plane of stance_ground_z under the legs that stood), and
   *  whether that is known (step 1). */
  Vec2 stance_lean_deg = Vec2{};
  bool stance_lean = false;
  /** Who stood last step, for support_mask's hysteresis; empty: no memory. */
  FixedVector<bool, kMaxLegs> support;
  /** The last allocation, for the steps that reuse its figures. */
  Real fraction = 1.0;
  Real reach_left = 1.0;
  Real min_margin_cm = kNoTravelMarginCm;
  int limiting_leg = kNone;
  int limiting_point = kNone;
  ReachLimit limit = ReachLimit::NONE;
  ReachLimit nearest_limit = ReachLimit::NONE;
  /** The correction that would hold the reference cannot all be given
   *  (with its hysteresis), and what the goal found stops it. */
  bool falls_short = false;
  ReachLimit goal_limit = ReachLimit::NONE;
  /** Each leg's baseline height at the last step that took time (for
   *  how far the stance itself turned since), and where each was last
   *  found standing still (for "a baseline is moving"). Empty: none yet. */
  LegValues prev_base_z;
  LegValues still_base_z;
  /** The last step's allocation was short of the plane; its loop asked
   *  past a per-axis limit; a rate cut its slew or its offsets; its
   *  offsets were held back behind the allocation's by the legs' rate. */
  bool saturated = false;
  bool axis_limited = false;
  bool rate_limited = false;
  bool legs_behind = false;
  /** The last step that moved the correction ramped it out open loop,
   *  along this path (the correction's way to zero on the tilt policy). */
  bool loop_open = false;
  TiltTarget ramp;
  /** A release: how long it has run closed loop (s), and that it has
   *  gone over to the open-loop ramp. */
  Real release_seconds = 0.0;
  bool release_open = false;
  /** How long the attitude has been missing (s), and how far the robot
   *  has gone meanwhile (cm). */
  Real loss_seconds = 0.0;
  Real loss_travel_cm = 0.0;
  /** G as the last step left it, for how fast the ground is turning
   *  (the speed cap's). */
  Vec2 prev_ground_deg = Vec2{};
  /** The legs' count at the last step; kNone before the first. */
  int leg_count = kNone;

  void reset() { *this = LawState(); }

  /** The offsets the motors carry over their own baselines (cm): last_dz
   *  with what each leg is held clear by. */
  LegValues true_offsets() const {
    LegValues out = last_dz;
    for (int index = 0; index < count(out) && index < count(held_cm); ++index) {
      out[index] += held_cm[index];
    }
    return out;
  }
};

/** Where the rider's preferred tilt is held. */
struct PreferenceSplit {
  /** The part that goes into what "level" means for the BASE (deg;
   *  pitch, roll): added to the tuning's level_reference_deg. */
  Vec2 base_deg = Vec2{};
  /** The pitch that is held in the seat (deg): Inputs::seat_preference_deg. */
  Real seat_deg = 0.0;
};

/**
 * The rider's preferred tilt (deg; pitch, roll), split between the base
 * and the seat. With a seat that can take a trim (seat) and the trim
 * switched on, the pitch is the seat's as far as the seat has room for
 * it: the base stays on its reference and keeps its legs' reach for the
 * ground. The seat's room is what the law gives its trim (Inputs::
 * seat_trim_low_deg .. seat_trim_high_deg, about where the rider has the seat,
 * within +-seat_trim_max_deg); what of the pitch does not fit there is the
 * base's again, so that a preference the seat cannot hold whole (a trim
 * limit under the preference's, a seat the rider has tilted near its
 * stop) is still held, by the legs, and not dropped. The roll is always
 * the base's (a seat has no roll axis), and so is the pitch on a robot
 * whose seat cannot hold it. The level assist's component and the dry
 * run both split with this, so that they cannot differ.
 */
inline PreferenceSplit split_preference(const Vec2 &preference_deg, bool seat,
                                        bool seat_covers_transients, Real seat_low_deg,
                                        Real seat_high_deg, Real seat_trim_max_deg) {
  PreferenceSplit out;
  out.base_deg = preference_deg;
  // (A room that is not a number is no seat: Law::step's own rule.)
  if (seat && seat_covers_transients && is_finite(preference_deg.x()) && is_finite(seat_low_deg) &&
      is_finite(seat_high_deg)) {
    const Real max_deg = max(0.0, seat_trim_max_deg);
    out.seat_deg = clamp(preference_deg.x(), max(-max_deg, min(0.0, seat_low_deg)),
                         min(max_deg, max(0.0, seat_high_deg)));
    out.base_deg[0] = preference_deg.x() - out.seat_deg;
  }
  return out;
}

struct Law {
  /** One step of the law, as the head of this file sets out. */
  static Outputs step(const Inputs &in, Real dt, const Tuning &tuning, LawState &state);
};
} // namespace rammp::level
