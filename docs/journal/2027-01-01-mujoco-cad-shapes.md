# Give the 3D robot the CAD's real shapes and mass spread

- **Date / commit:** 2027-01-01, made on `fa50bb2`, then put on top of `bf54a5b` (the commit that adds this file)
- **Branch:** `mujoco-sim`. The results are from the first base unless said
- **Environment:** WSL 2, Ubuntu 24.04, ROS 2 Jazzy, MuJoCo 3.12.0. Not the container. Default sim settings (2.0 kg, 200 mm) unless said

## Goal and success criteria

The owner asked for a model closer to the real STEP file.

1. What you see is the CAD's own surface, in the right place, without touching the physics or the 100 Hz loop.
2. What the robot bumps into follows the CAD with a few simple shapes.
3. Centre of mass and inertia come from the solids, with every guess written down.
4. The planar results, gains, limits and thresholds do not change.

## What changed

- `tools/cad_to_mujoco.py`: reads the STEP file, writes `rocko_cad.xml` and the `<inertial>` lines; `--check` compares the scene with the CAD
- `rocko_robot.xml`, `MujocoPlantModel.cpp`: use them. The mass settings now scale the CAD's inertia
- `body_width_m` is gone: only the old inertia box used it
- `tools/mujoco_plant_model_test.cpp`: the planar model is given the 3D model's inertias before the two are compared (same
  tolerances); new checks for scaling, contact, mass and the scene text

What the model now is, and every number: [mujoco-plant.md](../architecture/mujoco-plant.md).

## Against the CAD

| What | Result |
| --- | --- |
| Bounding box of each of the 15 drawn groups | every side within 0.2 mm; screws and wheel hubs within 0.8 mm |
| Outline from the front, side and top | 99.6, 99.5 and 99.7 % overlap |
| Inertia in MuJoCo against the script's | the same to the printed digits |
| Contact outline against the CAD's | 2.5 mm off on average, 9 mm at worst (before: 7.5 and 46 mm) |

The outline comparisons used throwaway scripts that are not in the repo. `--check` repeats the other two.

## Verification

| Tier | Command | Result |
| --- | --- | --- |
| 1 | `./build_ros.sh` with `ROCKO_SKIP_WIRINGPI=ON` | exit 0, no compiler warnings |
| 0 | `./verify_urdf.sh` | PASS |
| 2 | `./verify_mock.sh`, and `tank` | exit 0, exit 0 |
| 3 | `./verify_sim.sh scenarios` (planar) | exit 0 |
| 3 | `SIM_PHYSICS=mujoco ./verify_sim.sh scenarios` | exit 0; also exit 0 with 4.5 kg, 275 mm (U I V K T) |
| 3 | `SIM_PHYSICS=mujoco ./verify_sim.sh` | **exit 1: `S1` fails**, the other six pass |
| host | `tools/run_ladder.sh --host` (includes the 3D model test) | PASS |
| 3 | `./verify_sim.sh` (planar), `verify_supervisor.sh`, `verify_tools.sh` | not run |
| 4 | the robot | not run |

**`S1` on 3D physics** fails every time (5 of 5 runs: 0.026 to 0.028 deg, limit 0.01). Cause found:
[mujoco-plant.md](../architecture/mujoco-plant.md#what-was-checked). The threshold is not touched.

| Scenario, 3D physics | Before | After | Before, 4.5 kg 275 mm | After, 4.5 kg 275 mm |
| --- | --- | --- | --- | --- |
| U, largest pitch once settled | 0.039 deg | 0.027 deg | 0.034 deg | 0.044 deg |
| I, recovered from the push / peak | 0.900 s / 4.55 deg | 0.870 s / 4.13 deg | 0.960 s / 5.25 deg | 0.920 s / 5.25 deg |
| V, 90 % of the speed / peak pitch | 1.748 s / 1.29 deg | 1.746 s / 1.29 deg | 1.161 s / 1.47 deg | 1.195 s / 1.43 deg |
| K, 90 % of the speed / peak pitch | 2.029 s / 2.89 deg | 2.037 s / 2.92 deg | 1.749 s / 2.66 deg | 1.767 s / 2.65 deg |
| T, turned in 3 s | 119.6 deg | 118.1 deg | 74.1 deg | 69.3 deg |
| AB, fell after | 6.86 s | 6.87 s | not run | not run |

One run each, so small differences may be run-to-run spread.

**Cost:** ten physics steps (one 10 ms cycle) take a median 49 us, 52 us before. Loading the scene takes 80 ms, 6 ms before; that
happens once, at start-up. Measured on a laptop, not the Pi.

**The new checks can fail.** Broken on purpose, each then restored: inertia not scaled with the mass (1 check red), drawn shapes allowed to collide (1); for --check, no forward lean and a wrong inertia (12 of 18 red).

## What went wrong on the way

- **The first "after" run was against an old plugin**, because a second copy of the package in the workspace stopped the build.
  Every scenario said "could not judge". Thrown away.
- **A comparison script used about 30 GB of memory and very likely restarted WSL twice.** Results from around then were thrown away and
  rerun; the script now works in pieces (1.2 GB).
- **The first thinning library lost whole parts of screws and pulleys** (up to 22 mm off). VTK's keeps the plates, legs,
  bumpers and tyres within 0.3 mm; the worst, a thin nut, was 3.5 mm off.
- **One box around the head stuck out 66 mm behind it.** The comparison with the CAD showed it; convex hulls replaced it.

## The CAD and the repo disagree

Reported, not changed. Wheel radius (60 mm), wheel width and the sim's 388 mm between the wheels agree.

- Between the wheels' centres: 388 mm in the CAD, 320 mm in tank mode's YAML and `TankTeleop.py`, 100 mm in the URDF.
- Wheel radius: 60 mm in the CAD, 127 mm in tank mode's YAML, 15 mm in the URDF.
- Body, from guessed weights: about 4.4 kg and 276 mm, against the sim's 2.0 kg and 200 mm.

## Not checked

Weights, colours and balance point against the real robot; whether the robot was built as drawn; the
dev container.

## After the merge

On top of the Windows viewer's commits, the code was reviewed by two agents against the repo's reviewer definitions, and their findings were
fixed (one is left and named in `sim/mujoco_viewer.py`: a frozen window thread keeps a held key down). Rerun on the merged code:


| Tier | Command, from a clean clone at `938cbdf` | Result |
| --- | --- | --- |
| 0, 1, 2 | `verify_urdf.sh`; `build_ros.sh`; `verify_mock.sh`, and `tank`; `verify_supervisor.sh` | exit 0 each |
| 3 | `verify_sim.sh` and `scenarios`, planar; `verify_tools.sh` | exit 0 each |
| 3 | `SIM_PHYSICS=mujoco ./verify_sim.sh` | **exit 1: only `S1`** (0.030 deg, limit 0.01) |
| 3 | the same with `scenarios` | exit 0; `T` turned 115.9 deg |
| host | `tools/run_ladder.sh --host` | exit 0 |

After that only the viewer and docs changed. **Closing the viewer on Windows crashed** (1 of 12 tries): MuJoCo deletes its window while our
loop still uses it. Fixed: no crash in 80 more. But 4 of those 80 froze on closing instead; not solved.
