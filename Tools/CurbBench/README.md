# Curb bench

The curb planner and executor of RammsCore's controller as a command-line program, without Unreal: it plans and dry-runs a crossing per core, on Windows or Linux. They are [rammp-mobility](https://github.com/rammp-org/rammp-mobility)'s, plain C++, and are built here from the same copy of it that the plugin is built with (`Source/RammsCore/Private/ThirdParty/rammp-mobility`). Their own tests are there too.

[ramms-sim's `Scripts/curb_bench`](https://github.com/rammp-org/ramms-sim/tree/main/Scripts/curb_bench) tries a planner on thousands of crossings with it and reports where it holds.

| | |
|---|---|
| `src/curb_bench.cpp` | The program: a crossing a line in, its result a line of JSON out |
| `src/planner_input.cpp` | Reads the planner inputs RammsCore writes (`.planin`), and sets the tuning's fields by name |
| `shim/`, `tools/reflect.py` | Nothing of the bench's: a small stand-in for the part of Unreal that RammsCore's components use, and what Unreal's header tool would write for their headers. ramms-sim's `mujoco/robot_host` runs all of a robot's components on it, against its MuJoCo model |

## Build

Needs CMake 3.20 and a C++20 compiler (Visual Studio 2022 or later, GCC 13, Clang 18).

```bash
cmake -S Tools/CurbBench -B build/curb -DCMAKE_BUILD_TYPE=Release
cmake --build build/curb --config Release -j
ctest --test-dir build/curb -C Release           # the bench's own tests, and the stand-in's
```

## Use

```bash
echo "id=1 step=15.24 approach=10" | build/curb/curb_bench
curb_bench -j 24 < cases.txt > results.jsonl
curb_bench --cvars                                # every console variable that counts here, and what it is
curb_bench --cvar Ramms.Curb.RiseEarly=0 < cases.txt    # Curb.RiseEarly, the library's own name for it, does too
curb_bench --planners                             # the planners a case can name, and what each is
```

A case is a line of `key=value`, a value with spaces in quotes. A key it does not know, one given twice (a field of the tuning under both its names too) and a number that is none are errors: the case's result says which, and the program ends with 3.

| Key | What |
|---|---|
| `id` | Repeated in the result |
| `robot` | A `.planin` file: the robot, its start and its tuning. Without it, the made-up robot of RammsCore's tests |
| `step` | The curb's height (cm), + to climb, − to go down. The robot stands before it in the stance it was recorded in. **Without `step` the recorded crossing is planned as it was recorded** |
| `approach`, `gap`, `far_depth` | The edge off square (deg, + the right wheels first), how far ahead it is (120 cm), how deep the far surface goes (300 cm) |
| `near_rise`, `near_side`, `far_rise`, `far_side` | The surfaces' slopes across the edge and along it (deg). The robot stands along the near one |
| `entry` | The speed it comes in at (cm/s) |
| `planner` | Who plans it, and what the executor asks to be planned again on the way: `per-wheel` (without it, too) or `steady`, or one added to the library (a `CurbPlanner`) |
| `T.<field>` | A field of `FRammsCurbTuning`, by its name there or in the library: `T.LegSpeed=40` or `T.leg_speed=40`, `T.CenterOfMass=0,0,30` |
| `load`, `ahead`, `side` | The real rider, on a robot with a seat: his mass by the one planned for, and where he sits (cm). The plan is not told, unless `told=1` |
| `true_near`, `true_far` | How much higher the real surfaces are than the plan's (cm) |
| `ridge`, `ridge_past`, `kick_at`, `kick_pitch`, `kick_roll`, `seat_sag`, `drive_lag`, `lag_scale`, `stick` | The executor's other disturbances (`ExecDryRunOptions`) |
| `dt` | The executor's tick (1/60 s) |
| `exec=0`, `lines=1`, `trace=N` | Plan only; the plan's and the executor's lines too; a trace line every N ticks |
| `check=1` | What the library's two tests of a plan (`check_plan`, then `rehearse_plan`) find wrong with it. Every planner's plans are put to them as they are made, so nothing: this is to see that it is so |

The result has the plan's class and figures, `dry` (the plan followed open loop: `dry_run`) and `exec` (the executor closed round a kinematic robot: `exec_dry_run`).

**What it does not show.** The robot is kinematic. Nothing has inertia, no wheel slips and no motor is too weak. And a plan takes no time: one made on the move is taken up at once, where in Unreal the robot rolls on for the tenth of a second or so that it takes (`replan_delay_seconds`, for the executor's tests). A plan asked for on the way that finds no crossing is not taken up, and the run goes on by the one it has, with `replan_refused` saying why; there the curb controller ends the crossing and brakes the robot to rest.

## A robot's input

In RAMMS, `Ramms.Curb.PlanDumpPath <file>.planin` writes the next plan's input there. Ask for a crossing, and it is written. The file holds the robot's geometry and masses, so one of a private robot is private too. One that is damaged is refused with what is wrong with it.

## The same plans as in Unreal

The planner is pure: the same input gives the same plan. `ramms.Curb.PlanReplay` plans the same files in Unreal, with the same source files built by Unreal's own tools. On 2026-12-27, for 48 recorded Gen2 crossings, every plan was the same in the editor and here to the last digit printed, and so was every tick of the executor's 47 runs: the editor's built with Visual Studio on Windows, the bench with Clang on Linux. (Only what is said of the plan that was not kept may differ: how far it got before it was stopped turns on the threads.) To compare the executor's runs, give both the same tick: `Ramms.Curb.ReplayExecDt` is a float, so 1/60 there is `dt=0.01666666753590107` here.

Two things in the library are there for that, and for the same plans on every computer:

- **Equals keep one order when they are sorted**, whatever the standard library's own sort does with them. Two wheels are often equal, and which goes first is what the robot does.
- **Work done side by side never changes an answer.** In Unreal it is done on the engine's threads; here on the same one, for the bench plans a crossing per core already, and a plan started early is made only if it is asked for.

## The stand-in for Unreal

`shim/` has nothing to do with the planner any more. RammsCore's components (the bases, the drive modes, the seat, the level assist, the curb controller) are written against Unreal, and ramms-sim's `mujoco/robot_host` builds them on it: numbers, vectors, arrays, strings, console variables, tasks, objects with their properties, actors, a world with its ticks, timers and traces, and data tables. A new engine function in one of them may need a line there.

What Unreal would stop the editor on (a `check`, an index out of an array, an option or a map without the value) is an exception there in every build. (In the library an index past the end of a `std::vector` ends the program, here and in the bench. Its flags, `std::vector<bool>`, and its own small lists are not checked in a release build.) `shim_tests` holds it against what Unreal does: the order of equals, turns and transforms, timers, and what it stops on.
