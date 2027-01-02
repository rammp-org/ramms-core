#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "rammp_curb/stick.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"

/**
 * Stopping a robot short of a step that no crossing takes it over -- too high, too far off square,
 * nothing to land on beyond it -- while its rider drives it, until the rider says to drive on
 * anyway. Plain C++ fed a surface function and the stick, so that it can be tested on made-up input.
 *
 * step_in_way() finds what the wheels would run into or off, whatever fit_terrain() makes of it;
 * stop_room() how far ahead of it the robot has to brake; StopShort keeps the stop, and the rider's
 * way out of it.
 */
namespace rammp::curb {

// --- what is in the way ----------------------------------------------------------

/** What step_in_way looks along, and for. */
struct StepInWayInput {
  /** The chassis' horizontal centre and heading, world. */
  Vec2d origin = Vec2d{};
  Vec2d heading = Vec2d(1.0, 0.0);
  /** Every wheel, measured. */
  std::vector<TerrainWheel> wheels;
  /** How far ahead of each wheel's centre (cm): 20 m at the most. */
  float range_cm = 150.0f;
  /** A step lower than this, up or down, is driven over (cm). */
  float least_cm = 3.0f;
  /** A curb ahead that is known, and to be crossed: what is in the way of it is looked for, up to its
   *  edge. Towards it, and how far on from origin that way its edge is (cm). No normal: none. */
  Vec2d until_normal = Vec2d{};
  float until_cm = 0.0f;
  /** What rises higher than this is no curb (cm) -- a wall, a table, somebody's legs -- and is left
   *  to who drives the robot, but not what is beyond something thin. However deep it goes down, a
   *  drop is a step. */
  float most_rise_cm = 40.0f;
  /** Only what goes down is looked for. What goes up is no step, and ends the way of the wheel that comes
   *  to it; unless it is thin, as a rail or a board along an edge is: it is looked past. */
  bool drops_only = false;
};

/** The nearest step on the way of the robot's wheels. */
struct StepInWay {
  bool found = false;
  /** From the centre of the wheel that comes to it first to it, along its way (cm). */
  float ahead_cm = 0.0f;
  /** How much nearer its tyre is than its centre (cm): the wheel's radius, going straight on. */
  float tyre_cm = 0.0f;
  /** How far it goes up, or down (below 0) (cm), as far as it has within 10 cm of its edge; 0 for a
   *  drop with no ground in view below it. */
  float height_cm = 0.0f;
  /** A drop with no ground in view below it. */
  bool out_of_view = false;
  /** None found, but something too high to be a step is in the way: what is behind it is not seen. */
  bool hidden = false;
};

/**
 * The nearest step that the robot runs up against or off, going straight on: along the edges of every
 * tyre, from its wheel's centre on. A step is a change of height of least_cm or more within 4 cm of
 * the way, that stays or that is seen again beside itself. No step is: ground that slopes less than
 * 35 deg, a slot narrower than 6 cm across the way, a joint along it, or what a wheel stands on
 * already. surface_at(p, z) gives the height of the topmost surface over the world point p, false
 * where there is none.
 */
StepInWay step_in_way(const StepInWayInput &in,
                      const std::function<bool(const Vec2d &, double &)> &surface_at);

/**
 * How far the robot has to go, straight on, until the last of its wheels' centres is over the step that it
 * comes to first (cm), within in.range_cm of each wheel: met at an angle, one side of it is over long
 * before the other. The step's edge is taken to be straight. 0: there is none.
 */
double way_over(const StepInWayInput &in,
                const std::function<bool(const Vec2d &, double &)> &surface_at);

/**
 * step_in_way() for a robot that moves on the spot: turning about pivot (turn above 0 takes its heading
 * from x towards y; below, the other way), or, turn 0, sliding the way slide points. in.range_cm is
 * how far the wheel furthest from the pivot goes; the others go less. What it says is as from the
 * centre of the wheel that comes to the step first, on that wheel's way.
 */
StepInWay step_beside(const StepInWayInput &in, const Vec2d &pivot, double turn, const Vec2d &slide,
                      const std::function<bool(const Vec2d &, double &)> &surface_at);

/**
 * How far ahead of where it has to stand (cm) a robot going forward at speed_cm_s has to begin to
 * brake: on at its speed for run_on_seconds (until the next look, and until its wheels answer), then
 * braked at decel_cm_s2, eased in over ease_in_seconds; and short_cm to stand short of it. Going
 * backward it needs short_cm alone; a deceleration at or under 0 is taken as 1 cm/s^2.
 */
double stop_room(double speed_cm_s, double decel_cm_s2, double ease_in_seconds,
                 double run_on_seconds, double short_cm);

// --- the stop --------------------------------------------------------------------

struct StopShortSpec {
  /** Let go for the first (s), and then held forward for the second (s), with the robot at rest, the
   *  stick drives on. */
  double let_go_seconds = 0.3;
  double override_hold_seconds = 1.0;
  /** Driving on ends this far from where it began (cm) ... */
  double override_reach_cm = 200.0;
  /** ... or once the stick has not been forward for this long (s). */
  double override_lapse_seconds = 3.0;
  /** ... or turned this far from how it was then (deg). */
  double turned_deg = 60.0;
  /** Stopped, and then backed this far (cm): the stop is over. Coming on again is a new approach, and
   *  no word to drive on. (Turned away, a look ahead says whether it is.) */
  double leave_cm = 12.0;
  /** Turned, or moved, more than this (deg, cm) since the stick was last held forward: the next push
   *  is another try at the curb, and no word to drive on either. */
  double aimed_deg = 4.0;
  double aimed_cm = 5.0;
};

enum class StopShortState : std::uint8_t {
  /** Nothing is in the way. */
  CLEAR,
  /** Kept from going forward: turning and going back are the rider's. */
  STOPPED,
  /** The rider drives on all the same. */
  OVERRIDDEN,
};

/**
 * The stop at a step that is not crossed. Each look ahead says whether there is one within the room
 * the robot needs (stop, or clear where there is none); step() reads the stick each tick.
 *
 * Stopped, the robot is to be braked and kept from going forward. What the rider does then: turn or
 * back away; or let go, and hold the stick straight forward (StickGate, StickSpec) for
 * override_hold_seconds, and it drives on. The push that brought the robot there does not count,
 * however long it is held and however the hand on it wavers, nor one begun while it still brakes; nor
 * does the first push after the robot has been turned or moved, which asks for the curb to be crossed
 * from there; nor one straight from a stick pulled back, which has not been let go.
 *
 * It is the same for a robot that backs: told the stick, the speed and the heading the other way round,
 * forward is where it backs to. (So is step_in_way(), given the heading the other way round.)
 */
class StopShort {
public:
  void reset() { *this = StopShort(); }

  /** A look: there is a step within the room needed that is not crossed. Nothing changes where the
   *  robot is stopped already, or driven on at the rider's word. */
  void stop();
  /** A look: there is none. (Where the rider drives on, that goes on all the same.) */
  void clear();
  /** The rider's word by another way than the stick (a button): drive on. False where the robot is
   *  not stopped. */
  bool drive_on();

  /** What a tick is told. */
  struct Tick {
    double dt = 0.0;
    /** The stick, -1..1 each (StickGate::step). */
    double forward = 0.0;
    double turn = 0.0;
    double strafe = 0.0;
    /** How fast it goes forward (cm/s), where it is and which way it looks, world. */
    double speed_cm_s = 0.0;
    Vec2d at = Vec2d{};
    Vec2d heading = Vec2d(1.0, 0.0);
  };
  StopShortState step(const StopShortSpec &spec, const StickSpec &stick, const Tick &tick);

  StopShortState get_state() const { return state_; }
  bool is_stopped() const { return state_ == StopShortState::STOPPED; }
  bool is_overridden() const { return state_ == StopShortState::OVERRIDDEN; }
  /** Stopped, and come to rest. */
  bool is_resting() const { return is_stopped() && rested_; }
  /** Stopped: how long (s) the stick has been held forward for to drive on. */
  double get_held_seconds() const { return held_seconds_; }

private:
  void set(StopShortState state);

  StopShortState state_ = StopShortState::CLEAR;
  StickGate gate_;
  /** Stopped, how long it has stood (s), whether it stands, and how far it has backed since it first
   *  did, or went back without (cm). */
  double still_seconds_ = 0.0;
  bool rested_ = false;
  double backed_cm_ = -1.0;
  /** Where it was, and which way it looked: a tick ago; driven on, as that began. */
  bool placed_ = false;
  Vec2d at_ = Vec2d{};
  Vec2d heading_ = Vec2d(1.0, 0.0);
  /** The stick is pushed forward, or has not been let go for long enough yet (out_seconds_). */
  bool pushing_ = true;
  double out_seconds_ = 0.0;
  /** Not pushed, how long it has been near the middle, and not pulled back (s). */
  double middle_seconds_ = 0.0;
  /** That push is the rider's word to drive on, once it has lasted. */
  bool counts_ = false;
  /** Where the robot stood and looked as the last push ended. */
  bool aimed_ = false;
  Vec2d aimed_at_ = Vec2d{};
  Vec2d aimed_heading_ = Vec2d(1.0, 0.0);
  double held_seconds_ = 0.0;
  double idle_seconds_ = 0.0;
};

} // namespace rammp::curb
