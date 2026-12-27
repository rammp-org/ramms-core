# Curb bench

RammsCore's curb planner and executor (`Source/RammsCore/Private/Curb`) as a command-line program, without Unreal: the same source files, unchanged, compiled on a small stand-in for the part of Unreal's Core they use. It plans and dry-runs a crossing per core, on Windows or Linux, and runs the planner's own automation tests.

[ramms-sim's `Scripts/curb_bench`](https://github.com/rammp-org/ramms-sim/tree/main/Scripts/curb_bench) tries a planner on thousands of crossings with it and reports where it holds.

| | |
|---|---|
| `shim/` | The stand-in: numbers, vectors, arrays, strings, console variables, tasks; and for whole components, objects with their properties, actors, a world with its ticks, timers and traces, and data tables. Written for this |
| `tools/reflect.py` | Writes what Unreal's header tool would for the headers it is given (`.generated.h`): `StaticClass`, `Super`, enum names, a visit of every property |
| `standins/` | Four headers of this plugin's cut down to what the planner and executor need of them |
| `src/curb_bench.cpp` | The program: a crossing a line in, its result a line of JSON out |
| `src/planner_input.cpp` | Reads the planner inputs RammsCore writes (`.planin`), and sets the tuning's fields by name |
| `src/curb_tests.cpp` | Runs `Private/Tests/RammsCurb*Tests.cpp`, but for five files about what is not here (the curb assist, the stick, the wheel follower, the debug view, the editor's preferences): those run in Unreal only |

ramms-sim's `mujoco/robot_host` runs all of a robot's components on this stand-in, against its MuJoCo model.

## Build

Needs CMake 3.20, Python 3.8 and a C++20 compiler (Visual Studio 2022 or later, GCC 13, Clang 18).

```bash
cmake -S Tools/CurbBench -B build/curb -DCMAKE_BUILD_TYPE=Release
cmake --build build/curb --config Release -j
ctest --test-dir build/curb -C Release -j        # the tests: five minutes on one core
```

## Use

```bash
echo "id=1 step=15.24 approach=10" | build/curb/curb_bench
curb_bench -j 24 < cases.txt > results.jsonl
curb_bench --cvars                                # every console variable the curb code has, and what it is
curb_bench --cvar Ramms.Curb.RiseEarly=0 < cases.txt
```

A case is a line of `key=value`, a value with spaces in quotes. A key it does not know, one given twice and a number that is none are errors: the case's result says which, and the program ends with 3.

| Key | What |
|---|---|
| `id` | Repeated in the result |
| `robot` | A `.planin` file: the robot, its start and its tuning. Without it, the made-up robot of RammsCore's tests |
| `step` | The curb's height (cm), + to climb, − to go down. The robot stands before it in the stance it was recorded in. **Without `step` the recorded crossing is planned as it was recorded** |
| `approach`, `gap`, `far_depth` | The edge off square (deg, + the right wheels first), how far ahead it is (120 cm), how deep the far surface goes (300 cm) |
| `near_rise`, `near_side`, `far_rise`, `far_side` | The surfaces' slopes across the edge and along it (deg). The robot stands along the near one |
| `entry` | The speed it comes in at (cm/s) |
| `T.<field>` | A field of `FRammsCurbTuning`: `T.LegSpeed=40`, `T.CenterOfMass=0,0,30` |
| `load`, `ahead`, `side` | The real rider, on a robot with a seat: his mass by the one planned for, and where he sits (cm). The plan is not told, unless `told=1` |
| `true_near`, `true_far` | How much higher the real surfaces are than the plan's (cm) |
| `ridge`, `ridge_past`, `kick_at`, `kick_pitch`, `kick_roll`, `seat_sag`, `drive_lag`, `lag_scale`, `stick` | The executor's other disturbances (`FExecDryRunOptions`) |
| `dt` | The executor's tick (1/60 s) |
| `exec=0`, `lines=1`, `trace=N` | Plan only; the plan's and the executor's lines too; a trace line every N ticks |

The result has the plan's class and figures, `dry` (the plan followed open loop: `DryRun`) and `exec` (the executor closed round a kinematic robot: `ExecDryRun`).

**What it does not show.** The robot is kinematic. Nothing has inertia, no wheel slips and no motor is too weak. And a plan takes no time: one made on the move is taken up at once, where in Unreal the robot rolls on for the tenth of a second or so that it takes (`ReplanDelaySeconds`, for the executor's tests).

## A robot's input

In RAMMS, `Ramms.Curb.PlanDumpPath <file>.planin` writes the next plan's input there. Ask for a crossing, and it is written. The file holds the robot's geometry and masses, so one of a private robot is private too.

## The same plans as in Unreal

The planner is pure: the same input gives the same plan. `ramms.Curb.PlanReplay` plans the same files in Unreal. On 2026-12-25, for 104 recorded Gen2 crossings, every plan's figures were the same as the editor's to the last digit printed, and so was every one of the executor's 99 runs, built with Visual Studio and with Clang. To compare the executor's, give both the same tick: `Ramms.Curb.ReplayExecDt` is a float, so 1/60 there is `dt=0.01666666753590107` here.

Two things in the stand-in are there for that:

- **`TArray::Sort` keeps Unreal's order of equals** when there are few. Two wheels are often equal, and which goes first is what the robot does. With another order, 2 of the 99 runs changed, one's least margin from 3.9 to 4.6 cm.
- **Work done beside the plan** (`ParallelFor`, tasks) is done on the same thread, and a plan started early is made only if it is asked for.

What Unreal would stop the editor on (a `check`, an index out of an array, an option or a map without the value) is an exception here in every build: that case is an error, that test fails. `shim_tests` holds the stand-in against what Unreal does: the order of equals, turns and transforms, timers, and what it stops on.

Some of it is not the same to the last digit: `FMath::Atan2` is a polynomial in Unreal, and a vector is divided by way of a reciprocal. With both changed to that in a copy, 27 of 72 crossings changed in their last digits, and none in its plan.

What this folder needs from the curb code is that it stays free of the engine: a new Core type or function may need a line in `shim/`, and an include of the engine's does not belong in these files. The components are not free of it, and need no more than `shim/` has: a new engine function in one may need a line there too.
