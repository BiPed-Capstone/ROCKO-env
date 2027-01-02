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
- `hardware/sim/mujoco/rocko_robot.xml` says how the robot is put together; `flat.xml`, `bumps.xml` and `terrain.xml` are scenes
  around it; `rocko_cad.xml` is the CAD's shapes, made by a script. A new scene is a new file there, chosen with `world:=<name>`.
- Wheel sizes, masses, grip and gravity come from `rocko.urdf.xacro`, like the planar model's: one place to change. Only the
  physics follows them: the drawn wheels keep the CAD's 60 mm radius, and the drawn legs stay where they are.
- The motor, belt, command quantisation, encoder filter and IMU delay are the planar model's own code, reused.
- **Restart without a relaunch:** a message on `sim/restart` stands the robot at the start and holds it for 0.5 s. The viewer's R key
  sends it, pauses the drive command, and re-arms the tipover cutoff (`/tipover_rearm`). Only the simulator has this.
- **Why not the `mujoco_ros2_control` package?** It brings its own control node, reports wheel speed in rad/s (our
  interfaces use m/s) and the IMU as a separate sensor. We would test a different stack from the robot's.
- MuJoCo is optional at build time, so the Pi does not need it. Without it `physics:=mujoco` refuses to start and
  says what to install.

## The robot's shape, from the CAD

Measured in the team's SolidWorks export (`ROCKO_Assembly.STEP`, 2027-01-01; not in this repo, ask the mechanical team for it), in the pose its legs
have there:

| Quantity | CAD | Before |
| --- | --- | --- |
| Wheel diameter | 120 mm (goBILDA 3601-0014-0120) | 120 mm in the stack. This is the nominal part: a loaded tyre rolls on a little less, so [proposal 0007](../proposals/0007-measure-robot-parameters.md)'s measurement is still needed |
| Between the wheels' centres | **388 mm** | 320 mm in tank mode's YAML, 100 mm in the URDF |
| Wheel width | 32 mm | 30 mm, invented |
| Head plates (width x height x depth) | 319 x 151 x 261 mm, bottom 237 mm above the axle; its back slopes | none |
| Belt | 31 to 42 teeth = 1.355 | 1.355: confirmed |
| Motor | goBILDA 5204-8002-0005, 1150 rpm | the same speed, inferred |

### What you see and what it bumps into

- **What you see is the CAD's own surface,** with fewer triangles: 1.8 MB of text in `rocko_cad.xml`. The numbers are in
  the XML itself, not in mesh files, because the plugin sends the whole scene to the viewer as one text
  (1.9 MB, `/sim/scene_xml`) and the viewer may be on a machine without our files. It has no contact and no mass.
- **The colours are ours.** In the CAD file every part has the same default grey. The yellow mark on each tyre is ours too.
- **What it bumps into:** the convex hulls (the skin of a sheet stretched around it) of the head and of its bumpers, and
  for each leg two capsules, a box and a cylinder. The outline is 2.5 mm from the CAD's on average, 9 mm at worst.
- **The tyre** is still an ellipsoid touching in the middle. The CAD's tread is flat across its 32 mm.

In MuJoCo's own viewer window, key 1 hides and shows the CAD's shapes and key 3 the contact shapes.

### Mass: guesses spread over real shapes

**The file has no materials, so every mass is a guess.** What the CAD does give is how the mass is spread.
The script works out the centre of mass and the full inertia tensor from the exact solids with the guessed weights in the `PARTS` table
at the top of `tools/cad_to_mujoco.py` (for example a 1.0 kg battery, and printed parts at half the weight of solid PLA).

| Guess | Body mass | Centre of mass above axle | behind axle | Radius of gyration in pitch |
| --- | --- | --- | --- | --- |
| 1.0 kg battery, prints 30 % full | 3.8 kg | 279 mm | 13 mm | 95 mm |
| **1.0 kg battery, prints 50 % full (used for the spread)** | 4.4 kg | 276 mm | 10 mm | 98 mm |
| 2.1 kg battery, prints solid | 7.1 kg | 274 mm | 6 mm | 94 mm |

(Radius of gyration: put all the mass at this distance from the centre of mass and it is as hard to turn. Inertia = mass x radius squared.)

**How the settings scale it.** `body_mass_kg` and `wheel_mass_kg` multiply the whole tensor, as if every part got heavier by
the same factor. `com_height_m` moves the centre of mass and leaves the inertia about it alone.
`body_height_m` and `body_depth_m` do nothing here: only the planar model uses them. A measured inertia goes into the
`<inertial>` line of `rocko_robot.xml`.

- At the default 2.0 kg the pitch inertia is 0.0190 kg m2. The box used before gave 0.0283, and the planar model still
  uses it, so the two models no longer fall at the same rate: 2 to 35 deg takes 0.414 s here, 0.448 s there.
- **The defaults (2.0 kg, 200 mm) are not changed**, because every result in the journal and the tuned sim gains rest on
  them: weighing the robot ([guide](../guides/measure-inertia.md)) should settle it once. Until then pass
  `body_mass_kg:=4.5 com_height_m:=0.275` (the CAD's figures, rounded).

**Pitch 0 is the pose it balances in.** In the CAD's pose the centre of mass is about 10 mm *behind* the axle, so the sim's body
is turned 2.2 deg forward (1.2 to 2.7 deg over the guesses). The one measurement on the robot says the same way, further:
about 4.7 deg forward of level ([journal](../journal/2026-12-24-balance-point-offset-and-stand-test.md)).

### Remake or check it

On a laptop, from the repo root. Once:

```bash
python3 -m venv ~/cad-venv
~/cad-venv/bin/pip install cadquery-ocp==7.8.1.1.post1 mujoco==3.12.0
```

1. Write the shapes (about two minutes). This overwrites `rocko_cad.xml` and prints some lines:
   ```bash
   STEP=~/ROCKO_Assembly.STEP      # where your copy is
   ~/cad-venv/bin/python -I tools/cad_to_mujoco.py "$STEP"
   ```
2. Paste the three `<inertial>` lines and the `<frame>` it printed into `rocko_robot.xml`, over the old ones.
3. Check. Success: every line starts with `ok`.
   ```bash
   ~/cad-venv/bin/python -I tools/cad_to_mujoco.py "$STEP" --check
   ```

**Not checked by the script:** the simple shapes the legs bump into things with (`class="bump"` in `rocko_robot.xml`) are
typed in by hand. If the legs change in the CAD, change them too; key 3 in the viewer shows them.

## What was checked

`tools/run_mujoco_plant_test.sh` (host test, not a tier) requires:

- **agreement with the planar model** where both apply: falling, driving, a push, another set of parameters. Largest
  difference seen: 0.3 deg of lean and about 1 mm of wheel travel over 0.2 to 0.4 s. For this the planar model is given the
  3D model's inertias;
- **what only 3D has:** turning the right way and by the right amount, each encoder reading its own wheel, grip and
  slip, landing on the floor, refusing unknown scenes;
- **the CAD's shapes:** no contact, no mass, and the scene text alone rebuilds the scene.

`SIM_PHYSICS=mujoco ./verify_sim.sh` and `... scenarios` run Tier 3 on it, with the same thresholds.

**`S1` fails on 3D physics since the CAD's mass spread came in** (pitch moves 0.03 deg, limit 0.01). `S1` asks that a robot
started exactly upright stays exactly still, which only a perfectly symmetric one does. The CAD's is not: its centre of mass
is 2 mm to the left. That small push is enough to start the same 0.03 deg wobble that scenario `U` always had.
With the asymmetry removed `S1` passes at 0.0000 deg. Whether to change the check is a decision for a human.

On 3D physics `scenarios` has one more, `T`: turn on the spot and stop.

**First thing it showed:** the cascade could not turn
([H-14](../claude-analysis/balance-loop-findings.md#h-14--the-velocity-loops-drive-the-two-wheels-apart)). Fixed in the
model the same day, awaiting robot.

## How fast before it falls (simulation only)

Measured by hand on 2027-01-01 on the flat floor, with the sim's gains and the normal 0.35 m/s² ramp; 1 to 3 runs per number. A different
battery, weight or set of gains moves all of these, so **none of them is a limit for the real robot**.

| Test | 2.0 kg, 200 mm | 4.5 kg, 275 mm |
| --- | --- | --- |
| Speeding up slowly until it falls | 5.0 m/s | 4.7 m/s |
| A 100 deg/s push forward or back, worst one | survives 4.0, falls at 4.25 | survives 3.5, falls at 3.75 |
| Drive commands lost (the 0.2 s watchdog) | stops from 3.0 m/s, in 30 m; runs away at 3.25 | stops from 3.0 m/s, in 24 m; falls at 3.25 |

The first is where the wheels reach the motors' no-load speed and can no longer get under the body. **Losing the commands is the lower
limit:** letting the stick go ramps the speed down, and that worked up to 4.5 m/s. The watchdog steps it to zero instead. To brake,
the wheels must first run ahead of the body; above about 3.2 m/s what is left of the command seems too small for that, and the robot
speeds up. With the real gains (pitch p 10, here 15) a rough sum puts that point nearer 2 m/s; not tested. Whether the
watchdog should ramp is a human's decision: it is a safety behavior. The gamepad's default cap is 0.5 m/s.

## What it leaves out

- **The legs are stiff.** The real ones fold; here they are fixed in the CAD's pose, with no spring or play.
- **Parts the CAD does not have:** the IMU, the lidar itself (only its holder), the status screen, belts, wires.
- Battery, motors and circuit boards have their mass spread evenly through their shape. The motors' spinning parts are not modelled.
- A tyre is a hard shape with a grip number: no rubber deformation. Grip (1.0) and the resistance to twisting on the
  spot (3 mm) are invented.
- Motor dead band, battery sag, belt stretch and sensor noise, as in
  [sim-to-real-gap.md](sim-to-real-gap.md).
- "Forward" is taken to be the side with the eyes. Nobody has checked that a positive wheel command drives that way.
