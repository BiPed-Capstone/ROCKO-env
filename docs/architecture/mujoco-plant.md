# The 3D simulated robot (`physics:=mujoco`)

`SimPlant` can run on two kinds of physics. Everything around it (controllers, teleop, safeguards, the 14
interfaces, `verify_sim.sh`) is the same for both.

| `physics:=` | What it has | Use it for |
| --- | --- | --- |
| `planar` (default) | forward/back and pitch, wheels that never slip ([sim-plant.md](sim-plant.md)) | the fast, fully explained check: every equation is on one page |
| `mujoco` | 3D: turning, roll, two separate wheels, tyre grip, obstacles, landing on the floor | turning, disturbances on one wheel, slip, bumps, watching it |

[MuJoCo](https://mujoco.readthedocs.io) is a physics engine: given bodies, joints and contacts, it works out the
motion. To use it: [Drive the 3D sim](../guides/drive-the-3d-sim.md).

> **It is a model, not the robot.** Masses, grip, motor constants and delays are still estimates. A gain that
> works here is a candidate, never a result.

## How it fits together

```
controllers (unchanged) -> SimPlant (ros2_control plugin) -> PlantModel: planar  SimPlantModel.hpp
                                     |                                 or mujoco MujocoPlantModel.cpp
                                     +-- /sim/scene_xml, /sim/scene_pose --> sim/mujoco_viewer.py (only draws)
```

- `PlantModel.hpp` is the list of things `SimPlant` asks of any physics.
- `hardware/sim/mujoco/rocko_robot.xml` says how the robot is put together; `flat.xml` and `bumps.xml` are scenes
  around it. A new scene is a new file there, chosen with `world:=<name>`.
- Wheel sizes, masses, grip and gravity come from `rocko.urdf.xacro`, like the planar model's: one place to change.
- The motor, belt, command quantisation, encoder filter and IMU delay are the planar model's own code, reused.
- **Why not the `mujoco_ros2_control` package?** It brings its own control node, reports wheel speed in rad/s (our
  interfaces use m/s) and the IMU as a separate sensor. We would test a different stack from the robot's.
- MuJoCo is optional at build time, so the Pi does not need it. Without it `physics:=mujoco` refuses to start and
  says what to install.

## The robot's shape, from the CAD

Measured in the team's SolidWorks export (`ROCKO_Assembly.STEP`, 2027-01-01; not in this repo), in the pose its legs
have there:

| Quantity | CAD | Before |
| --- | --- | --- |
| Wheel diameter | 120 mm (goBILDA 3601-0014-0120) | 120 mm in the stack. This is the nominal part: a loaded tyre rolls on a little less, so [proposal 0007](../proposals/0007-measure-robot-parameters.md)'s measurement is still needed |
| Between the wheels' centres | **388 mm** | 320 mm in tank mode's YAML, 100 mm in the URDF |
| Wheel width | 32 mm | 30 mm, invented |
| Head (width x height x depth) | 319 x 151 x 261 mm, bottom 237 mm above the axle | none |
| Belt | 31 to 42 teeth = 1.355 | 1.355: confirmed |
| Motor | goBILDA 5204-8002-0005, 1150 rpm | the same speed, inferred |

**Mass and centre of mass** are not in the file (no material data). Estimated from each part's volume with guessed
densities and bought-part masses:

| Guess | Body mass | Centre of mass above axle |
| --- | --- | --- |
| 1.0 kg battery, prints 30 % full | 3.9 kg | 279 mm |
| 1.0 kg battery, prints 50 % full | 4.5 kg | 276 mm |
| 2.1 kg battery, prints solid | 7.1 kg | 274 mm |

The height hardly depends on the guesses; the mass does. Both are far from the sim's defaults (2.0 kg, 200 mm) and
outside the sweep's range (up to 2.6 kg and 260 mm). **The defaults are not changed**, because every result in the
journal and the tuned sim gains rest on them: weighing the robot
([guide](../guides/measure-inertia.md)) should settle it once. Until then pass `body_mass_kg:=4.5 com_height_m:=0.275`.

## What was checked

`tools/run_mujoco_plant_test.sh` (host test, not a tier) requires:

- **agreement with the planar model** where both apply: falling, driving, a push, another set of parameters. Largest
  difference seen: 0.3 deg of lean and about 1 mm of wheel travel over 0.2 to 0.4 s;
- **what only 3D has:** turning the right way and by the right amount, each encoder reading its own wheel, grip and
  slip, landing on the floor, refusing unknown scenes.

`SIM_PHYSICS=mujoco ./verify_sim.sh` and `... scenarios` run Tier 3 on it, with the same thresholds.

On 3D physics `scenarios` has one more, `T`: turn on the spot and stop.

**First thing it showed:** the cascade could not turn
([H-14](../claude-analysis/balance-loop-findings.md#h-14--the-velocity-loops-drive-the-two-wheels-apart)). Fixed in the
model the same day, awaiting robot.

## What it leaves out

- **The legs are stiff.** The real ones fold; here they are fixed in the CAD's pose, with no spring or play.
- The body's inertia is still the planar model's box, not the CAD's.
- A tyre is a hard shape with a grip number: no rubber deformation. Grip (1.0) and the resistance to twisting on the
  spot (3 mm) are invented.
- Motor dead band, battery sag, belt stretch and sensor noise, as in
  [sim-to-real-gap.md](sim-to-real-gap.md).
- "Forward" is taken to be the side with the eyes. Nobody has checked that a positive wheel command drives that way.
