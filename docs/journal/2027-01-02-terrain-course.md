# A terrain course for the 3D sim, and a higher top speed in its viewer

- **Date / commit:** 2027-01-02, on top of `e276838`
- **Branch:** `mujoco-sim`
- **Environment:** WSL 2, Ubuntu 24.04, ROS 2 Jazzy, MuJoCo 3.12.0; viewer on Windows 11

The owner asked for a higher top speed in the sim and terrain to drive over.

- `world:=terrain` (new scene, `terrain.xml`; the list of obstacles is at its top).
- The viewer's top speed is 2 m/s (was 0.5), with `--max-speed` to change it. **The real robot's limits are not changed**: the
  gamepad, the gains and the 0.35 m/s² ramp are as they were.

- **R restarts** (same day, a later commit): `SimPlant` listens on `sim/restart`, stands the robot at the start and holds it for 0.5 s.
  Meanwhile the viewer re-arms the tipover cutoff and sends no drive command, so the old speed times out instead of
  sending the restarted robot off. No controller changed.
- The window lists the keys, and says so when the robot has fallen.

## Verification

Driven straight down the course by a script, one run each:

| Body | Speed | Ramp | Result |
| --- | --- | --- | --- |
| 4.5 kg, 275 mm | 0.5 m/s | 0.35 m/s² | finished; pitch up to 16 deg |
| 4.5 kg, 275 mm | 1.0 m/s | 0.35 m/s² | finished; pitch up to 17 deg |
| 4.5 kg, 275 mm | 1.5 m/s | 0.35 m/s² | fell at 6.1 m (15 mm bump) |
| 4.5 kg, 275 mm | 2.0 m/s | 0.35 m/s² | fell at 4.3 m (10 mm bump) |
| 4.5 kg, 275 mm | 1.0 m/s | 0.7 m/s² | fell at 11.1 m (washboard) |
| 4.5 kg, 275 mm | 2.0 m/s | 0.7 m/s² | fell at 4.3 m (10 mm bump) |
| 2.0 kg, 200 mm | 1.0 m/s | 0.35 m/s² | stayed up but turned off the course: 15 m to the left at 19 m |
| 2.0 kg, 200 mm | 2.0 m/s | 0.35 m/s² | fell at 8.2 m (20 mm bump) |

Nothing corrects the heading, so a bump under one wheel turns the robot for good.

R, in the real viewer window: after three falls at 2 m/s in a row the robot stood at the start within 0.3 s and was still there 4 s later; the
same while driving at 1.4 m/s; afterwards it drove off and stopped normally. After it, `verify_sim.sh` and `scenarios` pass on
planar physics, `scenarios` passes on 3D, and the 3D default checks fail `S1` only, as before; `verify_mock.sh` passes.

Also: the up arrow held in the real viewer window reached 2.0 m/s and gave 0 when released; `tools/run_mujoco_plant_test.sh` (now
also loads this scene) and `tools/run_ladder.sh --host` pass. Not driven: the side lanes (hills, cobbles). The speed table was made
before the restart was added.
