# Give the simulated robot 3D physics (MuJoCo), shaped from the CAD

- **Date / commit:** 2027-01-01, built on `773f821` (the commit that adds this file)
- **Branch:** `mujoco-sim`, local; not pushed (owner's choice)
- **Environment:** WSL 2, Ubuntu 24.04, ROS 2 Jazzy, `ros-jazzy-mujoco-vendor` 0.1.2 (MuJoCo 3.12.0). Not the container

## Goal and success criteria

The owner asked for a full robot physics simulation for testing and iteration, then for a first MuJoCo version.

1. The robot's real controllers run unchanged against 3D physics.
2. Where the planar model applies, the two agree.
3. Turning, slip, obstacles and falling work, and a person can watch and drive.
4. The planar results do not change.

## What changed

- `PlantModel.hpp`, `MujocoPlantModel.hpp/.cpp`, `hardware/sim/mujoco/*.xml`: the 3D model and two scenes
- `SimPlant`: picks the physics; each joint now has its own position; feeds the viewer
- launch file, xacro, CMake (MuJoCo optional), `sim/check_sim_config.py` (text settings), `verify_sim.sh` (`SIM_PHYSICS`)
- `sim/mujoco_viewer.py`, `tools/mujoco_plant_model_test.cpp`, `tools/run_mujoco_plant_test.sh`

The reasons and the CAD numbers are in [mujoco-plant.md](../architecture/mujoco-plant.md).

## Verification

| Tier | Command | Result |
| --- | --- | --- |
| 1 | `./build_ros.sh` with `ROCKO_SKIP_WIRINGPI=ON` | exit 0, 2 packages |
| 0 | `./verify_urdf.sh` | PASS |
| 2 | `./verify_mock.sh` | exit 0 |
| 3 | `./verify_sim.sh`, `./verify_sim.sh scenarios` (planar) | exit 0, exit 0 |
| 3 | the same with `SIM_PHYSICS=mujoco` | exit 0, exit 0 |
| host | `tools/run_ladder.sh --host` (includes both plant model tests) | PASS |
| 1 | the package configured without MuJoCo | builds; `physics:=mujoco` then says what to install |
| 4 | the robot | not run |

Scenarios, planar against 3D: push recovered in 0.900 s / 0.900 s (peak 4.53 / 4.52 deg); speed step 90 % in 1.73 / 1.76 s;
key press 90 % in 2.03 / 2.03 s; wrong encoder sign falls at 6.87 / 6.87 s. An independent review then found nine problems (the 3D lean was 1 ms old, the
ladder script could not build the new test, H-14's arithmetic left out the belt); all fixed, and the 3D runs above are from after the fixes.

**The host test can fail.** Broken on purpose, each then restored: wheels swapped (2 checks red), belt ratio left out (5),
friction ignored (1), no IMU delay (7), centre-of-mass height ignored (1).

**With a CAD-like body** (4.5 and 6.0 kg, 275 mm; sim gains unchanged) scenarios U, I and V pass on both physics.

## What went wrong on the way

- **The unmodified code failed `C3`, and one 3D run failed `I`.** The WSL clock was being stepped by -1.3 s about every 30 s.
  With `systemd-timesyncd` off there were no steps in 90 s, and every check since has passed.
- **Flat-edged tyres turned wrongly**: they pivot on their outer edge. The contact shape now has a rounded tread.

## Found

[H-14](../claude-analysis/balance-loop-findings.md): the velocity loops drive the two wheels apart, so a turn command becomes
an endless spin. In the model; not seen or looked for on the robot. Not fixed here: it changes the cascade.

## Not checked

The dev container (the Dockerfile line is added, the image was not rebuilt); arm64 (the package is published for it);
the viewer on macOS; anything on the robot.
