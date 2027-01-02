# Robotic Assistive Mobility and Manipulation Simulation (RAMMS) Core Plugin

 This plugin provides foundational components and utilities for simulating
 robotic assistive mobility devices and manipulation tasks within Unreal
 Engine 5. It supports powered wheelchairs, robotic arms, grippers, and
 accessible environment interactions with realistic physics, sensor
 simulation, and control interfaces.

 Designed as a plugin for UE5, it can be added to any project by cloning or
 adding it as a git submodule within your project's `Plugins/` directory.

 For an example project, see the
 [RAMMS Sim Project](https://github.com/rammp-org/ramms-sim).

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Robotic Assistive Mobility and Manipulation Simulation (RAMMS) Core Plugin](#robotic-assistive-mobility-and-manipulation-simulation-ramms-core-plugin)
  - [Quick Start](#quick-start)
  - [Developing](#developing)
    - [Code style](#code-style)
    - [Levelling and curbs: rammp-mobility](#levelling-and-curbs-rammp-mobility)
  - [Components](#components)
    - [Mobility](#mobility)
    - [Manipulation](#manipulation)
    - [Environment](#environment)
    - [Sensors](#sensors)
  - [Kinova Gen3 Robotic Arm Controller](#kinova-gen3-robotic-arm-controller)
    - [Arm Configuration](#arm-configuration)
    - [Control Modes](#control-modes)
    - [Joint Configuration (`FRevoluteJointConfig`)](#joint-configuration-frevolutejointconfig)
  - [Robot Control Surface (`URammsRobotControlSurfaceComponent`)](#robot-control-surface-urammsrobotcontrolsurfacecomponent)
    - [Sources and holds](#sources-and-holds)
    - [The drive deadman](#the-drive-deadman)
  - [Sensor Components](#sensor-components)
    - [Time-of-Flight Sensor (`URammsToFSensorComponent`)](#time-of-flight-sensor-urammstfsensorcomponent)
    - [Sonar Sensor (`URammsSonarSensorComponent`)](#sonar-sensor-urammssonarsensorcomponent)
    - [IMU Sensor (`URammsIMUSensorComponent`)](#imu-sensor-urammsimusensorcomponent)
    - [Physics-rate IMU data (`URammsPhysicsImuSubsystem`)](#physics-rate-imu-data-urammsphysicsimusubsystem)
  - [GPU Ray Tracing System](#gpu-ray-tracing-system)
    - [Architecture](#architecture)
    - [Project Setup](#project-setup)
    - [Console Variables](#console-variables)
    - [Performance Profiling](#performance-profiling)
    - [CPU Fallback](#cpu-fallback)
  - [Sensor Visualization](#sensor-visualization)
  - [IK Solver System](#ik-solver-system)
    - [Shared Infrastructure](#shared-infrastructure)
      - [FK Pipeline (`ComputeChainKinematics`)](#fk-pipeline-computechainkinematics)
    - [Common Solver Parameters](#common-solver-parameters)
    - [Solver Comparison](#solver-comparison)
    - [DLS (Damped Least Squares)](#dls-damped-least-squares)
    - [FABRIK](#fabrik)
    - [CCD (Cyclic Coordinate Descent)](#ccd-cyclic-coordinate-descent)
  - [Blueprint API (`URammsIKLibrary`)](#blueprint-api-urammsiklibrary)
    - [`FIKSolveResult`](#fiksolveresult)
  - [URDF Export / Import](#urdf-export--import)
    - [Quick Start (URDF)](#quick-start-urdf)
    - [Exporting a Physics Asset to URDF](#exporting-a-physics-asset-to-urdf)
    - [Importing a URDF into a Physics Asset](#importing-a-urdf-into-a-physics-asset)
    - [Name Mapping](#name-mapping)
    - [Coordinate System Conventions](#coordinate-system-conventions)
    - [Module Reference](#module-reference)
    - [Running Tests](#running-tests)
  - [Dependencies](#dependencies)

<!-- markdown-toc end -->

## Quick Start

 1. Clone or add this repository as a git submodule in `Plugins/`.
 2. Open your UE5 project. The plugin is automatically detected and compiled.
 3. Enable the plugin in **Edit > Plugins** if not already enabled.
 4. Add the desired controller component to your actor (e.g.
    `UKinovaGen3ControllerComponent` for a robotic arm).

## Developing

If you want to contribute or customize the plugin, you can clone the repository
and set it up in your Unreal project. If you want to make changes to the code,
please follow the code style guidelines below.

### Code style

1. Ensure `clang-format` is installed
2. Ensure [pre-commit](https://pre-commit.com) is installed
3. Set up `pre-commit` for this repository:

  ``` console
  pre-commit install
  ```

This helps ensure that consistent code formatting is applied.

### Levelling and curbs: rammp-mobility

What keeps the base level, and what plans a curb crossing and carries it out, is a library of its own, [rammp-mobility](https://github.com/rammp-org/rammp-mobility): plain C++ that runs the same in Unreal, in a parallel simulation and on a robot. RammsCore has a copy of it, in `Source/RammsCore/Private/ThirdParty/rammp-mobility`, that is not to be edited here. A change to it is made and tested there; then, in this repository:

```sh
python Scripts/sync_rammp_mobility.py --rammp-mobility main
```

To try one here first, commit it in a checkout of rammp-mobility and give that: `--local ../rammp-mobility`.

What is RammsCore's own is all around it:

- For the levelling, `URammsLevelAssistComponent` (the switch, the claims on the motors, hand-overs), the plants that make a robot's joints into the law's legs, and the attitude sources (`Private/Level`).
- For the curbs, `URammsCurbNegotiationController` (what is measured, the terrain's traces, the motors, the stick, the modes, what is drawn) and `Private/Curb`. `RammsCurbLibrary.h` there is the way between Unreal's types and the library's. The library's settings are console variables, `Ramms.Curb.*`, and its plans are made on Unreal's threads.

[`Tools/CurbBench`](Tools/CurbBench/README.md) is the planner and its executor as a command-line program: it plans and dry-runs a crossing per core.

## Components

### Mobility

 | Component | Description |
 |---|---|
 | `URammsDifferentialDriveController` | Differential drive controller for powered wheelchair simulation |
 | `URammsDifferentialDriveLibrary` | Blueprint function library with differential drive helpers |
 | `URammpGen1ControllerComponent` | RAMMP Gen1 wheelchair base with linear and angular actuator control |

### Manipulation

 | Component | Description |
 |---|---|
 | `UKinovaGen3ControllerComponent` | Physics-based 7-DOF robotic arm controller with IK solvers |
 | `UGripperControllerComponent` | Gripper controller for robotic end effectors |
 | `URammsIKLibrary` | Static Blueprint function library exposing FK and IK solvers |

### Environment

 | Component | Description |
 |---|---|
 | `UVanRampComponent` | Accessible van ramp with animation control |
 | `UVanDoorComponent` | Accessible door interaction simulation |

### Sensors

 | Component | Description |
 |---|---|
 | `URammsToFSensorComponent` | Time-of-Flight distance sensor (single-point or NxM grid) with GPU ray tracing |
 | `URammsSonarSensorComponent` | Sonar / RADAR cone-beam distance sensor with GPU ray tracing |
 | `URammsIMUSensorComponent` | Inertial measurement unit (accelerometer, gyroscope, orientation) |
 | `URammsSensorRigComponent` | A robot's sensors as data (`FRammsSensorMount` list): builds ToF / Sonar / IMU components and streamed cameras at BeginPlay |
 | `URammsSensingBridge` | Remote Control JSON bridge: add / list / read sensors, start camera streams over RMSS |

 ---

## Kinova Gen3 Robotic Arm Controller

 `UKinovaGen3ControllerComponent` is the primary controller for articulated
 robotic arms. It reads joint angles from physics constraints on a
 SkeletalMesh, runs IK solvers to compute target angles, and drives the
 constraints to reach end-effector target poses.

### Arm Configuration

 | Property | Default | Description |
 |---|---|---|
 | `SkeletalMeshComponentName` | `"ArmSkMesh"` | Name of the SkeletalMeshComponent on the owning actor |
 | `EndEffectorBoneName` | `"end_effector"` | Bone or socket name at the arm tip |
 | `bAutoPopulateOnSkeletalMeshChange` | `true` | Auto-detect joints from the skeleton |

### Control Modes

 | Property | Options | Description |
 |---|---|---|
 | `ArmControlMode` | `JointControl`, `EndEffectorControl` | Direct joint angles vs. IK-driven end-effector targeting |
 | `ControlMode` | `PositionControl`, `VelocityControl`, `TorqueControl` | How joint targets are applied to physics constraints |
 | `TargetActor` | (Actor reference) | Actor whose world transform is the IK target. If unset, uses `TargetEndEffectorTransform` |

### Joint Configuration (`FRevoluteJointConfig`)

 The `Joints` array contains one entry per revolute (hinge) joint:

 | Property | Default | Description |
 |---|---|---|
 | `BoneName` | — | Skeleton bone this joint corresponds to |
 | `ConstraintName` | — | Physics constraint name (defaults to `BoneName` if unset) |
 | `ControlledAxis` | `Twist` | Constraint axis actuated: `Twist` (X), `Swing1` (Y), or `Swing2` (Z) |
 | `bInvertAxisForIK` | `false` | Flip the axis direction if it points the wrong way |
 | `AngleOffset` | `0.0` | Calibration offset (deg) between constraint zero and reference pose |
 | `MinAngleLimit` / `MaxAngleLimit` | `-180` / `180` | Joint limits in degrees |
 | `MaxAngularSpeed` | `90.0` | Maximum angular velocity (deg/s) |
 | `SpeedMultiplier` | `1.0` | Scale factor (0–1) on `MaxAngularSpeed` |
 | `MaxTorque` | `39.0` | Maximum torque (N·m) for torque-controlled joints |
 | `PositionStrength` | `5000000.0` | PD position gain for position-controlled joints |
 | `PositionDamping` | `0.0` | PD damping gain |

 ---

## Robot Control Surface (`URammsRobotControlSurfaceComponent`)

 One component per robot that gathers every `IRammsControlContributor` on the
 actor (drive modes, linkages, seat, arm teleop, cameras, curb crossings...)
 and the registry motors nobody claims (`motor.<id>`) into one list of
 controls, and routes commands to them by id: `SetControl`, `TriggerControl`,
 `ReleaseControl` (Blueprint and Remote Control), or the `IRammsControlSink`
 interface (input components, RammsAccess, panels). Control kinds:
 Continuous (a rate held while the input is held), Position and Velocity
 (targets), Enum, Action and Text.

### Sources and holds

 Every command names its source (`ERammsControlSource`). Autonomy outranks
 Remote, which outranks local input (Keyboard, Gamepad, Touch), which outranks
 Script. A Remote or Autonomy command holds its control over lower sources for
 `ExternalHoldSeconds` (0.3 s) after it was last sent; an equal or lower
 source yields at once. The source is whatever the caller passes: a Remote
 Control client can send as Autonomy.

 The robot's own controllers command through `SetControlInternal` /
 `TriggerControlInternal` (the stance a drive mode takes, a curb crossing
 holding the arm still). They are arbitrated and held like any command, but
 they are not a client: the deadman below neither watches them nor counts them
 as their source being there.

### The drive deadman

 A Continuous or Velocity control held by a Remote or Autonomy source springs
 back once nothing has been heard from that source on the surface for
 `DeadmanSeconds` (0.3 s) plus a grace of the last two frames:

 - Heard means any command from that source the surface applied (a set, a
   trigger, a release, of any control). It is per source, not per control:
   a client that sends its controls one request at a time is not taken for
   gone between them, and a control it set once stands while it keeps
   sending others. Remote Control carries no client identity, so two clients
   sending as the same source keep each other's commands alive.
 - A Continuous control goes back as a release from its source would: through
   its contributor's `ReleaseControl`, or `ApplyControl(DefaultValue)` where
   it cannot let go; a raw torque motor is commanded its default. A latched
   command (a drive's external input) goes back with it.
 - A Velocity control (a raw `motor.<id>` of a velocity actuator, in a robot's
   low-level mode) is commanded its default -- 0, stop -- rather than released:
   a released speed servo may coast, and a MuJoCo `<velocity>` actuator cannot
   let go at all.
 - Either way the hold goes, so local input takes over at once.
 - Not touched: Keyboard, Gamepad, Touch and Script commands; the robot's own;
   Position, Enum, Action and Text controls; a control another source has
   taken over; one a drive-mode switch moved to another contributor (the mode
   that stood down zeroed its own command).
 - A drive-mode switch carries held drive commands into the incoming mode as
   of when they were sent (`ReapplyHeldControl`): a client that went quiet
   before the switch gets no fresh lease from it.

 The deadman runs on the core ticker, only while it watches something, on
 real time (`FPlatformTime`): it springs back while the world is paused, and
 a client re-sending at 10 Hz keeps to it however the world is dilated. The
 grace of the last two frames' length means a long frame (an editor throttled
 to a few frames a second in the background, a hitch) is not taken for
 silence.

 `DeadmanSeconds` is a class default (`EditDefaultsOnly`), not
 Blueprint-visible, so neither a Blueprint graph nor Remote Control's property
 route can change it at run time. `ExternalHoldSeconds` stays
 Blueprint-writable; both are used within 0.1 to 2 s, whatever they hold.
 Reports go to `LogRammsControlSurface`: at Log (a refusal at Warning) at most
 every 5 s per surface, in between at Verbose.

 Clients: re-send held commands at 10 Hz or more and release them when done
 (ramms-tools' `hold`, `keep_alive` and `drive(seconds=)` do); RammsAccess
 re-sends every tick and zeroes on its own 250 ms watchdog first. Tests:
 `Ramms.Control.Deadman.*` (RammsCoreEditor).

 ---

## The normal stop, the emergency stop and a simulated power loss

Three separate things stop a robot.

### The normal stop (the stick let go)

Each robot's drive is authored with its own stop, as a power chair's controller is
programmed with a deceleration. On `URammsDifferentialDriveController`
("Drive | Braking"):

| property | default | what it is |
|---|---|---|
| `BrakeDeceleration` | 750 cm/s² | the programmed deceleration: the dial (author it at what the robot really stops at) |
| `BrakeRampInSeconds` | 0.1 s | its soft start (and taper) |
| `BrakeMotorTorqueShare` | 0.8 | the most of the drive motors' torque the stop's deceleration may ask for; the rest is the loop's that keeps the wheels on it |
| `BrakePitchShare` | 0.8 | the share of the load on the robot's other wheels that braking may take off them: under 1 every wheel stays on the ground; 0 switches the bound off |

The stop brakes at the programmed deceleration, unless a safety bound is lower: the
torque share, the pitch share and what the drive wheels grip (always).
`GetLastStopDecelerationCmS2()` and `GetLastStopBound()` say what the last stop
really braked at and which bound set it. A robot is authored with its deceleration at
what it really stops at on level ground (read there with those two); lowering it then
lengthens the stop and raising it shortens it, up to where a bound takes over -- on
RAMMP Gen1 the torque share is that bound on the level already, so a harder stop needs a
larger share too. The default of 750 asks for more than any of these robots' motors give,
so on a robot authored with it the bounds decide. The console variables
`ramms.Drive.BrakeTorqueShare` and `ramms.Drive.BrakePitchShare` take the two
shares' place on every robot, for A/B runs. On a backend without a torque hold or a
reading of the ground (Chaos) the stop is the brake ramp at `BrakeDeceleration` and
the two shares do nothing. A robot nobody re-authors stops exactly as before.

Driven by speed (velocity control), the drive wheels push the robot no harder than takes
`DrivePitchShare` ("Drive | Velocity Control", 0.8; 0 switches it off) of the load off its other
wheels, where the weight is thrown onto the drive wheels alone: one with nothing on the ground ahead of
them would pitch over onto its front, thrown into full reverse. With the stick pulled back it stops as
`BrakePitchShare` has it stop.

The holonomic mode ramps its body velocity to rest; `StopDeceleration` and
`StopYawDeceleration` (`URammsHolonomicDriveController`, "Holonomic | Holding")
set that rate, as asked, within two bounds it reads from what the robot stands on as
the stop begins (where the backend says: MuJoCo) for the way it travels: the supports
behind keep a fifth of their load, and the driven wheels' tyres a fifth of their grip
(and a turn, the grip at the wheel furthest from the centre of mass); never softer than
the hand-over rates for them. `GetLastStopDecelerationCmS2()`,
`GetLastStopYawDecelerationDegS2()` and `GetLastStopBound()` say what the last stop
braked at. 0: the hand-over rates, unbounded, as before they could be set.

### The emergency stop and a simulated power loss

Two latches on `URammsRobotBaseComponent` (`RammsRobotStop.h`), independent of each
other:

- **Emergency stop** (`TriggerEmergencyStop`, never refused): every drive command is
  ignored; the wheels' motors are switched off and their brakes closed at the e-stop
  value, with no bound for grip or pitching (they may lock and slide); every other
  actuator is held under power exactly where its setpoint is (one that was let go
  since its last command, where it was parked); a curb crossing ends
  where it is, the level assist freezes, a mode switch freezes. A motor whose
  torque is limited as the stop latches (a crossing's cap on how hard a landing leg
  presses) is held at its setpoint only as far as that limit lets it press where it
  stands: the limit goes with the stop, and held at a setpoint the limit kept it
  short of it would press for it with all it has. An actuator the robot owns that
  has no row of its own (an arm's joint, a gripper) is held where it STANDS: an arm's
  IK or its stow commands it well ahead of where it is in the middle of a move. It
  latches until `ResetEmergencyStop`, which is refused, saying why, while there is no
  power, a motion input is off centre (on the control surface or on a drive's own
  path, `SetDriveInput`, `SetExternalDriveInput`, `SetDriveCommand`: within the quiet
  time after it was let go too), or the robot has not been at rest.
- **Simulated power loss** (`SimulatePowerLoss`): the wheels' brakes close the same
  way and the wheels' motors give no torque; every other actuator is held by its own
  power-off brake where its joint STANDS as the brake closes -- not where it was
  commanded: a joint in the middle of a move, at its force limit or pressing on the
  ground is not driven on to its command -- and the controllers forget what they
  were doing. (In the simulator a brake with no torque figure, which does not slip,
  is the actuator's own servo pinned there, deaf to its control: its force then
  reads as the brake's holding force, not zero.) `RestorePower` is accepted (but see
  who may undo a stop, below) and completes by itself once the motion inputs are at
  centre and the robot is at rest. The controllers then start cold, as at spawn, and move nothing:
  the initial drive mode is selected but its stance is taken only when a drive mode
  is selected; the level assist returns to its authored switch with no preference;
  a curb crossing must be asked for again. Where the joints do not already stand in
  that stance (the power went in another mode, or with a joint the stance names
  moved off it), the robot does not drive until a drive mode is selected, and its
  stop status says so for as long (`Select a drive mode to go on ...`); the same
  after a reset of an emergency stop that caught a mode switch part way.

A crossing a stop ends is never taken up by itself. RAMMP Gen1's, stopped astride the
curb (a wheel already gone up for it), is kept as it stood: asked for again where it
stopped (`curb.negotiate`, the curb mode selected, curb assist with the stick pushed
forward) it is taken up from there in the direction it was going, paused until the stick
goes forward. Backing off is not one of its moves (once a wheel has lifted for the curb
the stick only pauses a crossing); by hand it is, and its status says how, or that it
cannot: the curb mode hands the robot back to the drive once the drive wheels bear on
the ground (read from the robot). A climb stopped before its rear omni wheels go over
the edge backs off with the drive wheels set down to where they were before the crossing
(each pair on the curb's top drops off it as it leaves); a descent stopped before its
drive wheels go over the edge, with the drive wheels down and the front omni wheels up
to where they were; one stopped later cannot be backed off by the drive. The lifts
moved, the crossing is not taken up. URammsCurbNegotiationController's planner cannot
yet begin astride a curb: its status says so, that the robot has to be lifted clear, and
that a drive mode selected there sets each raised wheel down on whatever is under it,
which can roll the robot and pitch it sharply. The arm's IK holds the arm on what the
stop held it at after either stop, until it is asked to move (a stow under way is ended
by a stop, not taken up again).

With both set the motors are in the power-loss condition; power back leaves the
emergency stop, and the reset then leaves that. After a reset or a restore the
wheels' stop brakes stay closed until a wheel is first given motor torque (the drive's
own hold taking a slope's pull, or the rider driving off), so a stopped robot does
not roll away at any point.

Any input source or remote tool fires them through the control surface's **Safety**
group, which a robot with a robot base carries unless it is authored without
(`URammsRobotControlSurfaceComponent::bExposeSafetyControls`; the two power controls
alone with `bExposeSimulatedPowerLoss`: a panel that draws every action as a button
puts "Cut power" beside the emergency stop):

| control | label | kind | |
|---|---|---|---|
| `safety.estop` | E-stop | action | the emergency stop; no source's hold on anything stands in its way |
| `safety.reset` | Reset E-stop | action | reset it; false while refused |
| `safety.power_loss` | Cut power | action | the simulated power loss |
| `safety.power_restore` | Restore power | action | power back |
| `safety.state` | Stop state | read | 0 running, 1 emergency stop, 2 power lost, 3 both |
| `safety.status` | Stop status | text | what is happening and what it waits for, with its severity |

Through `URammsControlInputComponent` they are keys like any other control: in the
RAMMS project's input map (`Scripts/pie_tests/base_component/make_input_assets.py`,
every robot family's map) **F** (or the left stick's click) is the emergency stop,
**=** held for a second resets it, **Page Down** cuts the power and **Page Up** held
for a second restores it, all reported as `Keyboard` (the stick's click as `Gamepad`).
The RAMMS control HUD (RammsUI, Sim look) puts them on its panel tray in two places (each
the one of its pair the stop state allows: E-stop or Reset E-stop, Cut power or Restore
power), all four on its Safety tab, and the stop state on its status strip; its buttons
act as `Touch`. A stop set at either is undone
at the other.

Either stop may be set by any source. A stop set by a person at the robot's own
controls (keyboard, gamepad, touch) is undone only by a person: a reset or a
restore asked by a remote tool, a script, autonomy or a Blueprint
(`ResetEmergencyStop` and `RestorePower` are asked as a script;
`ResetEmergencyStopBy` / `RestorePowerBy` name the source) is then refused, and the
status says where to undo it. A stop set by anything else, or in code, anyone may
undo.

**Who is a person is decided by the entry, not by the source a caller names.** The
reflected calls -- `TriggerControl` / `SetControl` / `ReleaseControl`, the interface's
`TriggerAction`, whatever reaches them (a Blueprint, Remote Control, Python,
ramms-tools' `--source`) -- take the source their caller gives, so for the stops one
naming `Keyboard`, `Gamepad` or `Touch` is asked as a script: it sets a stop as anyone
may (a stop that is then not a person's), and it does not undo a person's. Only the
robot's own controls in this process count as a person, through the C++-only
`IRammsControlSink::TriggerAtControls` (RammsControl), which
`URammsRobotControlSurfaceComponent::TriggerActionAtControls` implements: a key or
gamepad button through `URammsControlInputComponent` (not an action fed by its
Blueprint-callable `InjectAction`), a button of the RammsUI HUD drawn in this process.
A touch panel in another process (over Remote Control or RammsAccess) is therefore no
person: it can stop the robot, and undo a stop that it or another tool set, not one
set at the robot. The console's `Ramms.Stop.Reset` and `Ramms.Stop.PowerRestore` are a
developer's override: they undo a stop whoever set it (still not with a motion input
held or the robot moving).

**The status line says what is true, every frame** (`GetStopStatus`, `safety.status`).
What does not hold is said first, and a refusal or a pending restore is said beside it,
never in its place: a wheel or actuator the stop leaves without a brake (authored so,
or the backend has none: "NO BRAKE on ..."); the robot sliding on its braked wheels
("NOT HOLDING: sliding at ..."; from half a second after the latch, two quarter-seconds
over 3 cm/s that do not slow by 5 cm/s, going on the way it was going or downhill: a
robot braking from speed slows by tens of cm/s a quarter-second, and one rocking back on
its springs goes back the other way), and whether it gains speed; a joint that gives way
("NOT HOLDING: ... moved ... since the stop"; only one that can: with no power, one with
no power-off brake or a rated one; under an emergency stop, one held within the torque
limit it had as the stop latched, as the rest are held under power), from 0.3 s after
the latch going more than 0.1 rad in a quarter-second or standing 0.25 rad from where it
settled, before that more than 0.3 rad from where the latch found it -- a slide in its
own units, 1 cm, 2.5 cm and 3 cm (a joint held where it cannot slip is not judged: a fast
one runs on by what it covers in the frame before the stop reaches the physics, a
translator at 13 cm/s by 0.96 cm, and sprung ones swing), said for as long as the latch
stands; and
a robot resting tipped off wheels that bore it as it stopped (off for half a second),
said after the reset too, until it stands on them again. "braking" only while its speed
falls by 20 cm/s^2 or more; "moving" else; "It went N cm since the stop" once it has gone 10.

While a latch is set the surface refuses every other control, unless its contributor
says it moves nothing of the robot (`IRammsControlContributor::AllowsControlWhileStopped`:
cameras, the simulation's own controls, a curb controller's debug view); so does the
surface of an actor the robot carries that has no robot base of its own. What is
driven past the robot base stops too: the Chaos gripper keeps its grip and ignores
`Open` / `Close` from any caller, and lifts driven directly on their constraints
(`URammpGen1ControllerComponent` with `bUseRobotBase` off) end their ramps where they are. The console
has `Ramms.Stop.EStop`, `Ramms.Stop.Reset`, `Ramms.Stop.PowerLoss` and
`Ramms.Stop.PowerRestore` for every robot in the world (the two undos as the
developer's override). No key or gamepad button is bound to them.

**Brakes** are per motor, on its registry row (`FRammsMotorSpec`, "Motor | Brake"):
`bHasPowerLossBrake` (default yes; no: at a stop the motor is switched off and its
joint is free), `BrakeTorque` (a wheel's brake; on a position actuator its power-off
brake's figure, 0: it does not slip) and `EStopBrakeTorque` (what a wheel's brake
closes with at either stop; 0: `BrakeTorque`, and that being 0 too, what the motor
can apply). The rest is the robot's `StopSettings` (`FRammsStopSettings`): the brake
of an actuator with no figure, actuators without a row that have no brake, what a
reset waits for (0.3 s of quiet inputs, 0.5 s at rest under 2 cm/s, 2 deg/s and
0.2 rad/s, or cm/s on a slide; allowed all the same after 5 s of brakes slipping, so that the drive can
hold the robot), and whether a simulation reset clears the latches (yes, but for one a person set at the
robot's own controls: below). Each of
those rates is read as how far the chassis or the actuator went over the rest time,
not from one sample to the next: a held joint that trembles where it stands, or a
pose read with a little noise at a high tick rate, is at rest.

**How it is enforced.** A backend that can keeps the whole stop in the physics every
step (`IRammsActuationBackend::SetMotorStops`; MuJoCo: a switched-off actuator's gain
and bias are zeroed, a held one is pinned at its command, a stop brake is the joint's
friction raised, apart from the brakes controllers close), so that no writer on any
thread can move a stopped actuator. The robot base refuses every motor write while a
latch is set and tells the robot's controllers (`IRammsStopParticipant`) so that
their own state is in order afterwards. On a backend that cannot (Chaos) the base
carries the stop out with the calls it has: the wheels' motors at nothing and their
brakes closed, the servos left holding at the commands they have (told nothing: a
drive commanded where it reads would give up what it stands short of its command by
at every power cycle). There a wheel's brake is a lock with no
torque figure, a servo's drive is both its motor and its brake, and nothing is
enforced at the physics rate; a wheel whose row says it has a brake and the backend
has none for it is free, and the stop status names it. A robot without a robot base has no stop.

**A simulation reset** (sim.reset, a script's or a remote client's call to the MuJoCo manager) puts the robot
back at its start. A stop a script, a remote tool or the console set goes with it; one a person set at the
robot's own controls stays, whoever asked for the reset: the robot comes back at its start still stopped,
every actuator held afresh where it stands there (not where it was held before the reset, which it would be
driven back to), and the status says so and to undo it at the robot's own controls. A reset or restore
refused is said on the status line until what it was refused for has passed (the stick let go and quiet,
the robot at rest, power back), not for its five seconds regardless. The quiet time counts three of the
robot base's ticks besides its 0.3 s, as the surface counts frames, on every input path: a frame slower
than the quiet time is not a quiet time gone by.

RAMMP Gen1 stopped in a curb crossing with its drive wheels up stands on its front omni
wheels. Once the stop is left their hubs are held at rest until the lifts have the drive
wheels down and carrying load: by the curb mode after a reset, and after a power restore
under whichever mode the selector gives the robot (that mode's stick turns only the lifted
drive wheels meanwhile). No crossing starts until then.

Tests: `Ramms.Stop.*`, `Ramms.MuJoCo.Stop.*`, `Ramms.Drive.Plant.StopSetting` and
its neighbours.

 ---

## Sensor Components

### Time-of-Flight Sensor (`URammsToFSensorComponent`)

 Simulated Time-of-Flight distance sensor modeled after devices like the
 VL53L0X (single point) and VL53L5CX (8×8 zone grid). The sensor fires
 along its local **+X axis** and reports distance readings in centimeters.

 | Property | Default | Description |
 |---|---|---|
 | `SensorMode` | `SinglePoint` | `SinglePoint` or `Grid` (NxM zones) |
 | `MaxRange` | `400.0` cm | Maximum detection range |
 | `MinRange` | `1.0` cm | Minimum detection range |
 | `HorizontalFOV` | `45.0°` | Horizontal field of view (Grid mode) |
 | `VerticalFOV` | `45.0°` | Vertical field of view (Grid mode) |
 | `GridRows` | `8` | Number of grid rows (Grid mode) |
 | `GridColumns` | `8` | Number of grid columns (Grid mode) |
 | `UpdateRateHz` | `15.0` | Measurement rate (0 = every tick) |
 | `TraceChannel` | `Visibility` | Collision channel to trace against |
 | `bIgnoreOwner` | `true` | Ignore owning actor in traces |
 | `bUseGPURayTracing` | `true` | Use GPU compute shader when available |
 | `DistanceNoiseStdDev` | `0.0` cm | Gaussian noise standard deviation |

 **Output (`FToFSensorData`):**
 - `Distances` — `TArray<float>` of distance readings (row-major, -1 = no
   detection)
 - `NumRows` / `NumColumns` — Grid dimensions (1×1 for single point)
 - `bAnyHit` / `MinDistance` — Aggregate hit information
 - `Timestamp` — Seconds since game start

 **Blueprint API:**
 - `GetToFData()` — Latest measurement
 - `GetDistanceAt(Row, Column)` — Single cell distance
 - `MeasureNow()` — Immediate synchronous measurement (CPU path)
 - `OnToFDataUpdated` — Delegate fired each measurement cycle

### Sonar Sensor (`URammsSonarSensorComponent`)

 Simulated sonar / RADAR distance sensor with a cone-shaped beam
 approximated by multiple rays distributed in a golden-angle spiral. Fires
 along **+X** and reports the distance to the nearest obstacle.

 | Property | Default | Description |
 |---|---|---|
 | `MaxRange` | `400.0` cm | Maximum detection range |
 | `MinRange` | `2.0` cm | Minimum detection range |
 | `BeamHalfAngle` | `15.0°` | Half-angle of cone (total width = 2×) |
 | `NumRays` | `7` | Number of rays approximating the cone |
 | `UpdateRateHz` | `40.0` | Measurement rate |
 | `bUseGPURayTracing` | `true` | Use GPU compute shader when available |
 | `DistanceNoiseStdDev` | `0.0` cm | Gaussian noise standard deviation |

 **Output (`FSonarSensorData`):**
 - `Distance` — Closest obstacle distance (cm, -1 if none)
 - `bHit` — Whether any obstacle was detected
 - `HitLocation` / `HitNormal` — World-space impact point and surface normal
   (CPU path returns true geometric normal; GPU path returns an approximate
   normal derived from the ray/triangle front-face direction)
 - `HitActor` — The actor hit (CPU path only; null on GPU path)

 **Blueprint API:**
 - `GetSonarData()` — Latest measurement
 - `MeasureNow()` — Immediate synchronous measurement (CPU path)
 - `OnSonarDataUpdated` — Delegate fired each measurement cycle

 > **Note:** The GPU ray tracing path cannot resolve `HitActor`. If you
 > need actor identification, disable `bUseGPURayTracing` or perform a
 > supplementary CPU trace from the `OnSonarDataUpdated` delegate.

### IMU Sensor (`URammsIMUSensorComponent`)

 Simulated inertial measurement unit measuring linear acceleration,
 angular velocity, and orientation. Attaches to any bone or socket and uses
 the component's world transform as the sensor frame.

 | Property | Default | Description |
 |---|---|---|
 | `bIncludeGravity` | `true` | Include gravitational acceleration in output |
 | `Source` | `Auto` | Where readings come from: `Auto` (the engine that simulates the body the sensor rides on), `Chaos`, `MuJoCo`, `Kinematic` (see below) |
 | `UpdateRateHz` | `100.0` | Measurement rate |
 | `bUsePhysicsVelocity` | `true` | Use physics velocity (avoids double-differentiation jitter); off under `Auto` means `Kinematic` |
 | `AccelSmoothingFactor` | `0.0` | EMA filter for accelerometer (0 = none, 1 = max) |
 | `GyroSmoothingFactor` | `0.0` | EMA filter for gyroscope |
 | `AccelDeadBand` | `0.0` cm/s² | Accelerometer dead-band threshold |
 | `GyroDeadBand` | `0.0` °/s | Gyroscope dead-band threshold |
 | `AccelNoiseStdDev` | `0.0` cm/s² | Accelerometer Gaussian noise |
 | `GyroNoiseStdDev` | `0.0` °/s | Gyroscope Gaussian noise |
 | `OrientationNoiseStdDev` | `0.0°` | Orientation Gaussian noise |
 | `AccelBias` | `(0,0,0)` | Constant accelerometer bias (sensor-local, cm/s²) |
 | `GyroBias` | `(0,0,0)` | Constant gyroscope bias (sensor-local, °/s) |

 **Output (`FIMUSensorData`):**
 - `LinearAcceleration` — Sensor-local frame (cm/s²)
 - `AngularVelocity` — Sensor-local frame (°/s)
 - `Orientation` — World-space quaternion
 - `Timestamp` — Seconds since game start
 - `Source` — The engine the reading came from: `Chaos` / `MuJoCo` (physics rate) or `Kinematic`
 - `SimTimeSeconds` — Chaos / MuJoCo: the engine's time of the state the reading ends at (0 for `Kinematic`)

 **Blueprint API:**
 - `GetIMUData()` — Latest measurement
 - `GetActiveSource()` — The source of the latest measurement
 - `OnIMUDataUpdated` — Delegate fired each measurement cycle

 **Sources.** Under `Auto` (with `bUsePhysicsVelocity`) the sensor asks
 `URammsPhysicsImuSubsystem` for its frame: MuJoCo for a URLab body (or
 anything attached below one), Chaos for a simulating primitive or skeletal
 bone, else `Kinematic`. With an engine's samples a measurement covers the
 whole interval since the previous one, as a real IMU's filtered output
 does: the accelerometer reads the point's velocity change over the interval
 divided by the engine time it spans (gravity then added as an accelerometer
 feels it), the gyroscope the mean angular velocity (the turn over the
 interval divided by its time), both in the sensor frame halfway through the
 turn. No new engine step since the last measurement repeats it, as does a
 moment (up to a second) in which the engine has no sample (its body handed a
 new physics proxy, its scene recompiled). `Kinematic`
 differences the component's transform at the game rate (over the time since
 the last measurement). Filters, dead-bands, noise, bias and `bIncludeGravity`
 apply the same way to every source.

 ---

### Physics-rate IMU data (`URammsPhysicsImuSubsystem`)

 A world subsystem that tracks points on bodies and keeps the physics
 engine's sample of each, every physics step: the IMU component's source, and
 the sensing bridge's for bodies that carry no IMU component. Everything is in
 world space and Unreal units at the point (`FRammsImuSample`: location cm,
 orientation, velocity cm/s, angular velocity °/s, proper acceleration cm/s²
 — what an accelerometer reads, +|g| up at rest, about 0 in free fall —,
 angular acceleration °/s², the gravity the engine applies to that body, and
 the engine time of the state).

 - `TrackPose(Component, Bone, LocalPose, Preferred, IdleTimeoutSeconds)` /
   `Track(...)`, `GetSample`, `Untrack`, `GetTrackedSource`,
   `GetTrackedBodyName`, `GetTrackedBody`.
 - `EnableHistory(Handle)` keeps every physics step's sample in a ring
   (`HistoryCapacity` = 1024, over 2 s of MuJoCo's 500 Hz);
   `ReadHistory(Handle, Since, Max, Out)` returns those from a sequence number
   on (`Since` < 0: none, just the cursor), the next cursor and how many were
   dropped. The sequence goes on when a point moves to another engine. The
   ring keeps complete samples only: a Kinematic point's first two frames (a
   pose, then a velocity) and an engine's first step on a body (or on its new
   physics proxy) carry no acceleration and are left out, so every row has a
   measured acceleration.
 - At most `MaxTrackedPoints` = 64 points per world (IMU components and bridge
   reads together); more are refused. The sensing bridge (`TrackBridgePose`)
   may hold at most `MaxBridgePoints` = 32 of them, so a Remote Control client
   that leaves points behind cannot take the robots' own IMU components'. A
   refusal is logged once, not on every retry, until a point is tracked again.
 - Every point is resolved again each second, and at once when its provider
   reports its body gone: a robot whose physics comes up later, that is handed
   to another engine (a URLab robot switched to Chaos), or a component moved
   onto another body follows.

 Engines plug in as `IRammsImuProvider`s through `RammsImuProviders::Register`:

 | Provider | Module | Samples |
 |---|---|---|
 | Chaos | RammsCore | After every solver step (a sim callback's PostSolve): the body's velocity at its centre of mass and angular velocity, accelerations as their change over the step (the step that ends at the sample), the lever arm to the point. Gravity is the solver's for that body (its gravity group's; none when its gravity is off). Stamped with the step's end. A body whose physics state is recreated is followed to its new proxy on the next read (a sample or a history read). |
 | MuJoCo | RammsMujocoSupport | After every URLab step: `mj_rnePostConstraint`, then `mj_objectVelocity` / `mj_objectAcceleration` of the body frame and the lever arm. By default the acceleration the integrator applied, (qvel after − qvel before) / timestep, over the step that starts at the sample (a step ahead of Chaos' in phase); `ramms.Imu.MuJoCoAcceleration 1` reports MuJoCo's own accelerometer convention, the forward pass's qacc, instead. Stamped with the step's start (the state its forward pass computed; RK4: the end, its last stage's state). Serves a body only while its compiled scene has it: until the scene compiles, when it fails to, or once a recompile leaves the body out, the point is Kinematic. A body Unreal poses (mocap) is left to Kinematic. |
 | Kinematic | RammsCore | The point's frame differenced at the game rate. |

 Over Remote Control (`URammsSensingBridge`, `Private/RammsSensingBridgeImu.cpp`;
 accelerations read as an accelerometer does, sensor frame; velocity and
 orientation world):

 - `ReadBodyImuJson(Actor, Body, Options)` — a reading of any body (a MuJoCo
   body, a component, a bone; `""` the actor's main body), options `offset`,
   `rotation`, `source`. `sim_time` only when there is a sample.
 - `ListImuBodiesJson(Actor)` — the bodies an engine simulates, and which one
   `""` reads.
 - `ReadImuSamplesJson(Actor, Target, Options)` — every physics step's sample
   since a cursor: `Target` an IMU sensor's name or a body; options as above
   plus `since` (omitted or -1: start now) and `max`; returns `samples`
   (`seq`, `sim_time`, `linear_acceleration`, `angular_velocity`,
   `angular_acceleration`, `linear_velocity`, `orientation`), `next`,
   `dropped`, `rate_hz`.
 - `StartImuStreamJson(Actor, Target, Options)` / `StopImuStream(Actor, Target)`
   — the same samples streamed over RMSS (play worlds only; starts the server).
   Options add `port` and `channel` (-1: the lowest from 1000 that no other IMU
   stream and no camera stream source uses; a channel a camera source uses is
   refused). Each game
   tick with new samples sends one `FrameData` message, fmt `imu_f64x18`,
   w = samples, h = 1, 18 little-endian float64 per sample: seq, sim_time,
   linear acceleration xyz (cm/s²), angular velocity xyz (°/s), angular
   acceleration xyz (°/s²), linear velocity xyz (cm/s, world), orientation
   xyzw (world). Stream id `imu/<actor name>/<target>`; the metadata names the
   fields, units, source, actor, target, body, `first_seq`, `count`,
   `dropped`. `GetStreamStatusJson` lists IMU streams with role `imu`.

 Points the bridge tracks are dropped after 10 s without a read; it holds at
 most 32 (`MaxBridgePoints`) of a world's 64. At most 8 IMU streams run per
 world (`URammsImuStreamSubsystem::MaxStreams`; a restart takes its own
 place); a stream no RMSS client has subscribed to (its channel, or every
 channel) for 30 s stops by itself, and nothing is built for a channel nobody
 wants. The stream's `port` is clamped to 1..65535. Body and target names are
 at most 256 characters.

 ---

### Sensor Rig (`URammsSensorRigComponent`)

 A list of `FRammsSensorMount`s (name, kind, parent component, socket,
 relative location / rotation, and the kind's settings), built into real
 components at BeginPlay and at runtime through `AddMount` (which replaces a
 mount of the same name, or changes nothing when the new one cannot be built) /
 `RemoveMount`. Every sensor traces / looks along its local +X. A mount whose
 parent component does not exist is skipped with a warning. Names are 1 to 64
 characters of `A-Z a-z 0-9 _ -` (no `.`: it separates the parts of an object
 path) and may not end in `_depth`, `_dmv`, `_seg` or `_stream`: those are the
 names of a camera's capture passes and stream source, and a camera whose pass
 names another object already holds is not built (creating a pass over another
 object of its name would be fatal). A mount's location, rotation, fields of
 view and ranges must be finite, its location at most 1 km from the parent
 along each axis; ranges are clamped to 1 km.

 | Kind | Builds |
 |---|---|
 | `ToF` | `URammsToFSensorComponent` (grid when Rows x Columns > 1) |
 | `Sonar` | `URammsSonarSensorComponent` (`SonarConeDeg` is `BeamHalfAngle`, the cone's half-angle) |
 | `IMU` | `URammsIMUSensorComponent` |
 | `Camera` | `UIntrinsicSceneCaptureComponent2D` (1 to 4096 pixels each way), plus a `URammsStreamSourceComponent` `<Name>_stream` forwarding only that camera |

 A camera with base channel `C` (`StreamChannel`, or -1 for the lowest `C`
 none of whose four channels a stream source or an IMU stream in the world
 uses) streams colour on `C`, depth on `C+100`, motion on `C+200` and the
 segmentation mask on `C+300`, under the stream ids `camera/<Name>/color`,
 `camera/<Name>/depth`, `motion/<Name>`, `mask/<Name>` (see RammsStreaming's
 `RammsCameraStreams.h`). Cameras that ask for a channel are built first; one
 whose channels another source or an IMU stream already uses streams on a free
 one instead (with a warning). An IMU stream, likewise, never takes a camera's
 channel (`Private/RammsStreamChannels.h` keeps both apart). A camera replaced
 through `AddMount` keeps its channel. Names are per actor, so every frame
 carries `actor` (the owner's path): a client picks a robot's camera by actor,
 never by name alone.

 A rig camera costs nothing until camera streams start: it is registered with
 `UCameraCaptureSubsystem` (render targets, depth / motion / mask passes) by
 `URammsSensingBridge::StartCameraStreams` (or `bStartCaptureOnBeginPlay`), at
 once when added while the streams are on, and unregistered by
 `StopCameraStreams`; a capture session somebody else runs does not take rig
 cameras in. `bStartStreamServerOnBeginPlay` / `bStartCaptureOnBeginPlay`
 start the RMSS server and camera streams, turning on the channels the rig's
 cameras ask for; `CaptureEveryNFrames` and `bSaveCaptureToDisk` apply only to
 a capture session the rig starts.

 `URammsSensingBridge` exposes the same to Remote Control
 (`/Script/RammsCore.Default__RammsSensingBridge`), plain strings in and JSON
 out: `ListSensorsJson`, `AddSensorJson` (snake_case mount JSON),
 `RemoveSensor`, `ReadSensorJson`, `ReadSensorsJson`, `StartCameraStreamsJson`,
 `StopCameraStreams`, `GetStreamStatusJson`, `GetSegmentationClassesJson`.
 Remote Control is reachable from the network, so the bridge is bounded: actor
 paths of at most 1023 characters made of names that already exist (looked up,
 never added to the name table), finite numbers, at most 16 rig sensors per
 actor and 8 rig cameras per world, no disk writes (`"save_to_disk": true` is
 refused), and changes need a play world (PIE or a game), never the editor's
 level or a class default. Capture state is world-wide, so camera streams only
 add to it and take back exactly what they added: `StartCameraStreamsJson`
 turns channels on (never off), changes the rate only when asked, starts the
 capture session only if it is not running (one it starts writes nothing to
 disk), and refuses a port another program already listens on;
 `StopCameraStreams` unregisters the rig cameras the streams registered, stops
 the session only if the streams started it, and turns back the channels, rate
 and disk writes they changed. A capture session somebody started for
 recording keeps running as it was. `GetStreamStatusJson` says so in
 `capture.streams_on` / `capture.started_by_streams`.

 Segmentation and RammsUI's camera projector both use the custom-depth
 stencil. While segmentation is on, CameraCapture gives every primitive its
 class value as stencil, overwriting the 200 a `URammsCameraProjectorComponent`
 target surface is marked with (`TargetStencilValue`) and its grid mesh's
 `PGMCustomStencilValue` (1). A world that uses both lists those values in
 `ReservedStencilValues` under `[/Script/CameraCapture.CameraCaptureSegmentationSettings]`
 in `DefaultGame.ini`: surfaces already rendering custom depth with a reserved
 value keep it (and read as that value in the mask).

 ---

## GPU Ray Tracing System

 The ToF and Sonar sensors can optionally use GPU-accelerated ray tracing
 via a compute shader with DXR inline ray tracing (`TraceRayInline`). This
 uses hardware RT cores when available and falls back to software ray
 tracing otherwise, enabling massively parallel sensor simulation without
 depending on specific GPU hardware.

### Architecture

 ```
 Sensor Component (Game Thread)
   │  BuildRayInputs()         ← Generate rays from sensor config
   │  SubmitGPUMeasurement()   ← Queue rays for GPU dispatch
   ▼
 FRammsSensorRayTracer (Public API)
   │  SubmitTraces()           ← Create readback, add to view extension
   ▼
 FRammsSensorViewExtension (Render Thread)
   │  PostTLASBuild_RenderThread()  ← Called after TLAS is built each frame
   │  DispatchSensorTrace()         ← Transform rays to TLAS space, dispatch
   ▼
 RammsSensorTrace.usf (GPU Compute Shader)
   │  TraceRayInline(TLAS, ...)     ← DXR inline ray query per thread
   ▼
 GPU Readback → HarvestGPUResults() → Sensor Data + Debug Visualization
 ```

 **Key files:**

 | File | Description |
 |---|---|
 | `Shaders/Private/RammsSensorTrace.usf` | HLSL compute shader (64 threads/group) with TraceRayInline |
 | `Public/RammsSensorTypes.h` | `FSensorRayInput`/`FSensorRayOutput` POD structs with compile-time layout validation |
 | `Private/RammsSensorTraceShader.h` | C++ compute shader class (`FRammsSensorTraceCS`) — private, not part of public API |
 | `Public/RammsSensorRayTracer.h` | Public API: `SubmitTraces`, `IsRequestReady`, `HarvestResults` |
 | `Private/RammsSensorRayTracer.cpp` | Scene View Extension, RDG dispatch, TLAS coordinate transform, readback |

 **TLAS coordinate space:** UE 5.7 builds the TLAS in camera-relative
 coordinates (offset by `PreViewTranslation ≈ -CameraPosition`). The
 system automatically transforms ray origins from world space to TLAS
 space before dispatch. Directions are unaffected.

### Project Setup

 GPU sensor ray tracing requires:

 1. **DirectX 12** with ray tracing support enabled:
    ```ini
    ; DefaultEngine.ini [/Script/WindowsTargetPlatform.WindowsTargetSettings]
    DefaultGraphicsRHI=DefaultGraphicsRHI_DX12
    ```

 2. **Ray tracing enabled** in project settings:
    ```ini
    ; DefaultEngine.ini [/Script/Engine.RendererSettings]
    r.RayTracing=True
    ```

 3. **Lumen Hardware Ray Tracing** to populate the TLAS:
    ```ini
    ; DefaultEngine.ini [/Script/Engine.RendererSettings]
    r.Lumen.HardwareRayTracing=True
    ```

 > **⚠ Important:** Do **not** use `r.RayTracing.ForceAllRayTracingEffects=1`
 > as it breaks `DrawDebugMesh` rendering (used for sensor shape
 > visualization). Lumen Hardware Ray Tracing naturally populates the TLAS
 > without this side effect.

### Console Variables

 | CVar | Default | Description |
 |---|---|---|
 | `r.Ramms.SensorGPUTrace` | `1` | Enable/disable GPU ray tracing for sensors (0 = off) |
 | `r.Ramms.SensorDebugMode` | `0` | Shader diagnostic mode — replaces rays 0–1 with TLAS probes and input echoes. Only for debugging; corrupts the first 2 results. |

### Performance Profiling

 The GPU dispatch pass is named `RammsSensorTraceDispatch` and appears
 automatically in Unreal's built-in profiling tools:

 - **`stat gpu`** — Per-pass GPU timings in the viewport
 - **GPU Visualizer** (`Ctrl+Shift+,`) — Detailed GPU timeline

 Typical cost is negligible for small ray counts (64–256 rays). For
 large-scale simulations, increase `NumRays` or `GridRows`/`GridColumns`
 while monitoring the GPU timeline.

### CPU Fallback

 If the GPU path is unavailable (no DX12, no RT support, or
 `r.Ramms.SensorGPUTrace=0`), sensors automatically fall back to CPU
 `LineTraceSingleByChannel`. The `MeasureNow()` Blueprint function always
 uses the CPU path for immediate synchronous results.

 > **⚠ Collision filtering differences:** The GPU ray tracing path traces
 > against the full scene TLAS and **does not honor** `TraceChannel` or
 > `bIgnoreOwner`. These properties are greyed out in the editor when
 > `bUseGPURayTracing` is enabled. If per-channel or per-actor filtering
 > is required, disable GPU tracing on that sensor to use the CPU path.
 > The GPU path also cannot resolve `HitActor` (always `nullptr`).

 ---

## Sensor Visualization

 Both ToF and Sonar sensors support shape visualization in the editor
 viewport and during gameplay, following the same pattern as the
 CameraCapture plugin's `IntrinsicSceneCaptureComponent2D`.

 - **ToF (Grid mode)** draws a frustum defined by `HorizontalFOV ×
   VerticalFOV` with near/far planes at `MinRange`/`MaxRange`
 - **ToF (SinglePoint mode)** draws a line along +X with a crosshair at
   `MinRange`
 - **Sonar** draws a cone with circular cross-sections at near and far
   distances

 | Property | Default (ToF) | Default (Sonar) | Description |
 |---|---|---|---|
 | `bDrawShapeInEditor` | `true` | `true` | Show shape in editor viewport |
 | `bDrawShapeInGame` | `false` | `false` | Show shape during gameplay |
 | `ShapeColor` | Cyan | Orange | Outline color |
 | `ShapeLineThickness` | `0.5` | `0.5` | Line width |
 | `bDrawShapePlanes` | `true` | `true` | Draw filled translucent planes |
 | `ShapePlaneColor` | Cyan (5% alpha) | Orange (5% alpha) | Fill color |

 When `bEnableDebugDisplay` is enabled during gameplay, hit rays are drawn
 in **green**, hit points as **red** dots, and miss rays in **yellow**
 (dark yellow for ToF).

 > **Note:** Shape visualization draws in the editor viewport when
 > `bDrawShapeInEditor` is enabled, and during gameplay when
 > `bDrawShapeInGame` is enabled. The sensing pipeline (GPU/CPU traces,
 > logging) only runs in game worlds.

 ---

## IK Solver System

### Shared Infrastructure

 All three solvers (DLS, FABRIK, CCD) share the same core:

 - **`ComputeChainKinematics`** — Forward kinematics from joint angles to
   world-space joint positions, axes, and end-effector transform.
 - **`ApplyAngleLimits`** — Joint limit enforcement with optional escape margin.
 - **`RotationErrorAxisAngleRad`** — Shortest-path rotation error as a
   world-space axis-angle vector.
 - **Bone-derived kinematic chain** — `JointLocalTransforms`, `JointAxesLocal`,
   and `EndEffectorOffset` are derived from the reference skeleton so FK
   matches the physics simulation exactly.

#### FK Pipeline (`ComputeChainKinematics`)

 1. Start from `BaseTransform` (world-space arm base).
 2. For each joint `i` (root to tip):
    - Apply `JointLocalTransforms[i]` (parent-to-joint at q=0).
    - Record `JointPosWorld[i]` and transform `JointAxesLocal[i]` to world.
    - Apply revolute rotation `FQuat(AxisWorld, q_i)` about the axis.
 3. Apply `EndEffectorOffset` after the last joint.

### Common Solver Parameters

 These apply regardless of which solver is selected:

 | Parameter | Default | Description |
 |---|---|---|
 | `IKSolverType` | `DLS` | Active solver: `DLS`, `FABRIK`, `CCD` |
 | `IKPositionTolerance` | `1.0` cm | Position convergence threshold |
 | `IKRotationTolerance` | `5.0` deg | Rotation convergence threshold |
 | `TaskSpaceMask` | `{true x6}` | Which DOFs to solve: `[X, Y, Z, Rx, Ry, Rz]` |
 | `IKTargetChangePosThreshold` | `0.01` cm | Min target position change to trigger re-solve |
 | `IKTargetChangeRotThreshold` | `0.1` deg | Min target rotation change to trigger re-solve |

 Set the orientation entries of `TaskSpaceMask` to `false` for position-only
 solving (faster, fewer DOFs to satisfy).

### Solver Comparison

 |  | DLS | FABRIK | CCD |
 |---|---|---|---|
 | **Algorithm** | Full Jacobian pseudoinverse | Per-joint scalar DLS (Gauss-Seidel) | Exact hinge-plane angles |
 | **FK per iteration** | 1 | 1 | N (per joint) |
 | **Joint update** | All at once (matrix solve) | Sequential, linearized with residual tracking | Sequential, exact geometry |
 | **Orientation** | Coupled in 6×N Jacobian | Separate refinement pass | Blended per-joint |
 | **Cost per iter** | 1 FK + matrix solve | 1 FK + N dot products | N FK evaluations |
 | **Convergence** | Fast (global optimal) | Fast (linearized) | Moderate (greedy) |
 | **Best for** | General-purpose, highest quality | Lightweight, no matrix library needed | Simple, robust |

 ---

### DLS (Damped Least Squares)

 The default and most capable solver. Builds the full 6×N Jacobian each
 iteration and solves: `dq = W J^T (J W J^T + λ²I)⁻¹ e`.

 | Parameter | Default | Description |
 |---|---|---|
 | `MaxIKIterations` | `300` | Maximum iterations per solve |
 | `IKDampingFactor` | `0.1` | Damping λ — higher = more stable near singularities, less precise |
 | `IKStepClip` | `0.2` rad | Per-joint step clamp per iteration (~11.5°) |
 | `JointWeights` | (uniform) | Per-joint weight diagonal `W`. Higher = more responsive |
 | `bEnableNullSpaceOptimization` | `false` | Bias angles toward preferred pose without affecting EE |
 | `NullSpaceGain` | `0.1` | Null-space bias strength (0–1) |
 | `NullSpaceBias` | (empty) | Preferred joint angles (deg) for null-space optimization |

 **Tuning:**
 - Raise `IKDampingFactor` (0.2–0.5) if the arm oscillates near singularities.
 - Lower `IKStepClip` for smoother but slower convergence.
 - Use `JointWeights` to make wrist joints lighter than shoulder joints.

 ---

### FABRIK

 A per-joint Jacobian-column solver using the same math as DLS but without
 the matrix solve. For each joint (tip to root), it computes a scalar DLS
 step from the Jacobian velocity column, then subtracts its predicted EE
 movement from the residual so the next joint sees the corrected error:

 ```
 Jv_i = axis_i × (EE - joint_i)                     // Jacobian velocity column
 dq_i = (Jv_i · dp_residual) / (Jv_i · Jv_i + λ²)  // scalar DLS
 dp_residual -= Jv_i * dq_i                          // Gauss-Seidel update
 ```

 This gives Gauss-Seidel-like convergence from a single FK evaluation
 per iteration.

 | Parameter | Default | Description |
 |---|---|---|
 | `FABRIKMaxIterations` | `200` | Maximum iterations |
 | `FABRIKPositionTolerance` | `1.0` cm | Position convergence threshold |
 | `FABRIKAngleGain` | `1.0` | Multiplier on the scalar DLS step (1.0 = optimal) |
 | `FABRIKMaxAngleStepDeg` | `12.0°` | Per-joint step clamp per iteration |
 | `FABRIKLimitEscapeDeg` | `2.0°` | Max step to move off a joint limit when stuck |
 | `FABRIKOrientationIterations` | `10` | Separate orientation refinement passes after position |
 | `FABRIKOrientationGain` | `0.5` | Orientation refinement strength |

 **Tuning:**
 - Increase `FABRIKMaxIterations` or `FABRIKMaxAngleStepDeg` if the arm
   doesn't reach the target.
 - `AngleGain > 1.0` is more aggressive but can overshoot.
 - Set `FABRIKOrientationIterations = 0` for position-only solving.

 ---

### CCD (Cyclic Coordinate Descent)

 Classic CCD constrained to 1-DOF hinge joints. Unlike FABRIK, it
 recomputes FK for each joint during the sweep, giving exact
 (non-linearized) geometry. For each joint it projects the joint-to-EE
 and joint-to-target vectors onto the hinge plane (perpendicular to the
 joint axis) and computes the exact signed angle between them.

 When orientation is enabled, each joint blends a position delta and an
 orientation delta (rotation error projected onto the joint axis).

 | Parameter | Default | Description |
 |---|---|---|
 | `CCDMaxIterations` | `100` | Maximum iterations |
 | `CCDPositionGain` | `1.0` | Scale on hinge-plane angle (1.0 = full correction) |
 | `CCDOrientationGain` | `0.3` | Orientation blend weight (0 = position only) |
 | `CCDMaxAngleStepDeg` | `12.0°` | Per-joint step clamp per iteration |

 **Tuning:**
 - CCD costs more per iteration (N FK evals) but needs fewer iterations for
   simple targets.
 - Increase `CCDOrientationGain` if EE orientation matters more than position.
 - Lower `CCDPositionGain` (0.5–0.8) to reduce oscillation.

 ---

## Blueprint API (`URammsIKLibrary`)

 All solvers and FK are exposed as static `BlueprintCallable` functions:

 ```cpp
 // Forward kinematics
 static FTransform ComputeForwardKinematics(
     const FTransform& BaseTransform,
     const TArray<float>& JointAnglesDeg,
     const TArray<FTransform>& JointLocalTransforms,
     const TArray<FVector>& JointAxesLocal,
     const FTransform& EndEffectorOffset,
     bool bReturnEEOnly);

 // IK solvers — all return FIKSolveResult
 static FIKSolveResult SolveIK_DLS(...);
 static FIKSolveResult SolveIK_FABRIK(...);
 static FIKSolveResult SolveIK_CCD(...);
 ```

### `FIKSolveResult`

 | Field | Type | Description |
 |---|---|---|
 | `bSuccess` | `bool` | Whether convergence tolerances were met |
 | `JointAngles` | `TArray<float>` | Solved joint angles (degrees) |
 | `PositionError` | `float` | Final position error (cm) |
 | `RotationError` | `float` | Final rotation error (degrees) |
 | `IterationsUsed` | `int32` | Iterations consumed |

 ---

## URDF Export / Import

 The plugin includes Python scripts for converting between Unreal Engine
 Physics Assets and [URDF](http://wiki.ros.org/urdf) (Unified Robot
 Description Format) files. This enables interoperability with ROS, MoveIt,
 PyBullet, MuJoCo, and other robotics tools.

 The scripts run inside the **UE Editor Python console** and require no
 external dependencies beyond the Python standard library.

### Quick Start (URDF)

 1. Enable the **Python Editor Script Plugin** in
    **Edit > Plugins > Scripting**.
 2. Open the **Output Log** (**Window > Developer Tools > Output Log**) and
    switch the input dropdown from *Cmd* to *Python*.
 3. Select a **PhysicsAsset** in the Content Browser.
 4. Run:

 ```python
 from urdf.urdf_editor_utils import export_selected_to_urdf
 export_selected_to_urdf()
 ```

 The URDF file is written to `<ProjectDir>/urdf/<asset_name>.urdf`.

### Exporting a Physics Asset to URDF

 `export_selected_to_urdf()` exports the currently selected Physics Asset.
 It automatically resolves the associated skeletal mesh and uses the
 skeleton's reference pose for bone transforms.

 ```python
 from urdf.urdf_editor_utils import export_selected_to_urdf

 # Defaults — auto-names from the asset, writes to <Project>/urdf/
 export_selected_to_urdf()

 # Full options
 export_selected_to_urdf(
     robot_name="my_robot",             # <robot name="...">
     output_dir="C:/output",            # output directory
     include_collision=True,            # include <collision> geometry
     include_inertia=True,              # include <inertial> properties
     mapping_file="C:/map.json",        # optional bone↔link name overrides
     skeletal_mesh_path="/Game/MyMesh", # explicit skeletal mesh (auto-detected if omitted)
 )
 ```

 You can also call the exporter directly with an asset path:

 ```python
 from urdf.urdf_exporter import export_urdf

 export_urdf(
     physics_asset_path="/Game/Robots/Arm/gen3_6dof_PhysicsAsset",
     output_path="C:/output/kinova_gen3.urdf",
     robot_name="kinova_gen3",
 )
 ```

 **What the exporter does:**

 - Exports the T3D representation of the Physics Asset to extract body
   setups (collision shapes, mass) and constraint templates (joint types,
   limits, axes).
 - Reads bone world transforms from the skeleton reference pose.
 - Builds a kinematic tree from constraint parent/child relationships,
   detecting and excluding loop-closure constraints (URDF requires a tree).
 - Converts collision geometry (boxes, spheres, capsules, convex hulls →
   cylinders) into URDF `<collision>` elements.
 - Outputs joint types: `revolute`, `prismatic`, `fixed`, or `continuous`
   based on constraint settings and limits.
 - Applies automatic corrections for misaligned bone orientations and
   snaps near-cardinal joint axes to clean values.

### Importing a URDF into a Physics Asset

 `import_urdf_to_selected()` applies URDF data to the currently selected
 Physics Asset.

 ```python
 from urdf.urdf_editor_utils import import_urdf_to_selected

 # Physics-only: apply mass, inertia, and joint limits
 import_urdf_to_selected("C:/path/to/robot.urdf")

 # Full import: also create collision bodies from URDF geometry
 import_urdf_to_selected("C:/path/to/robot.urdf", mode="full")
 ```

 | Mode | What it configures |
 |---|---|
 | `physics_only` | Mass, inertia tensors, joint limits, drive parameters |
 | `full` | Everything above + collision shapes from URDF geometry |

### Name Mapping

 The tooling automatically matches URDF link names to UE bone names using
 case-insensitive comparison with underscore/prefix stripping and fuzzy
 matching. For cases where auto-matching isn't sufficient, provide a JSON
 override file. Both flat and nested formats are supported:

 ```json
 { "base_link": "root_bone", "link_1": "shoulder_bone" }
 ```

 ```json
 {
   "links": { "base_link": "root_bone", "link_1": "shoulder_bone" },
   "joints": { "joint_1": "shoulder_constraint" }
 }
 ```

 Pass it via the `mapping_file` parameter on export or import.

### Coordinate System Conventions

 | | URDF | Unreal Engine |
 |---|---|---|
 | **Units** | meters, radians, kg | centimeters, degrees, kg |
 | **Handedness** | Right-handed, Z-up | Left-handed, Z-up |
 | **Y axis** | Points left | Points right (negated) |

 All conversions are handled automatically. The Y axis is negated when
 transforming positions, quaternions, and joint axes between the two
 coordinate systems.

### Module Reference

 All scripts live in `Content/Python/urdf/` within the plugin directory.

 | Module | Description |
 |---|---|
 | `urdf_editor_utils.py` | One-click export/import entry points for the UE Editor |
 | `urdf_exporter.py` | Core export logic (Physics Asset → URDF) |
 | `urdf_importer.py` | Core import logic (URDF → Physics Asset) |
 | `urdf_parser.py` | Pure-Python URDF XML parser and writer |
 | `t3d_physics_parser.py` | Parser for UE T3D Physics Asset export format |
 | `urdf_utils.py` | Unit conversions and coordinate transforms |
 | `name_mapping.py` | Bone ↔ URDF link name matching and JSON overrides |

### Running Tests

 The test suite can be run outside of Unreal Engine (no `unreal` module
 required).  [pytest](https://docs.pytest.org/) is needed (`pip install pytest`):

 ```console
 cd Plugins/RammsCore/Content/Python
 python -m pytest urdf/test_urdf.py -v
 # or without pytest:
 python urdf/test_urdf.py
 ```

 ---

## Dependencies

 - **Eigen** — Matrix operations for DLS and rotation error computation.
   Included as a third-party dependency.
 - **PhysicsCore / Chaos** — Physics constraint reading and actuation.
 - **RHI / RHICore / RenderCore / Renderer** — GPU ray tracing infrastructure
   (inline RT compute shader dispatch, RDG graph, TLAS access). Only used
   when `bUseGPURayTracing` is enabled on sensor components.
 - **Projects** — Plugin shader directory registration.

