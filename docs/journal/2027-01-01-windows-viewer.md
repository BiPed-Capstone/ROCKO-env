# 2027-01-01: the 3D viewer runs on Windows

- **Date / commit:** 2027-01-01, on top of `fa50bb2`; before the robot got the CAD's mass spread
- **Branch:** `mujoco-sim`
- **Environment:** Windows 11, WSL 2, Ubuntu 24.04, ROS 2 Jazzy, MuJoCo 3.12.0, Python 3.12; GeForce RTX 3080, 144 Hz monitor

**Why:** inside WSL every picture is copied to Windows, so a 1700 x 950 window got 27 to 39 frames a second.

## What changed

- `sim/mujoco_viewer.py` also runs with Windows' Python. `sim/viewer_link.py` (new) holds the two ways to reach the
  simulation: ROS topics, or on Windows a helper started inside WSL that passes poses out and drive commands in.
- The plugin publishes a pose every control cycle (100 a second, was 50), so a fast window has something new to draw.
- Inside WSL the viewer draws with the graphics card. That freed about five processor cores and did not raise the frame rate.
- The arrow keys work while held: the command builds up, and is zero when the key is let go. Space is no longer needed.

How to run it: [drive-the-3d-sim.md](../guides/drive-the-3d-sim.md#on-windows).

## Verification

| Check | Result |
| --- | --- |
| The scene drawn from Windows, 1700 x 950 | 144 frames a second, the monitor's limit; slowest 1% of frames 8 ms |
| Poses reaching Windows | 100 a second, longest gap 24 ms |
| Commands stop while driving at 0.2 m/s (a hung viewer) | the robot stopped within 0.13 m |
| Keys in the real window; then closing it | commands arrived; window and helper both ended |
| `--gif` with the viewer inside WSL | written |
| `SIM_PHYSICS=mujoco ./verify_sim.sh`, and `scenarios` on both physics | exit 0 each |
| `tools/run_ladder.sh --host` | exit 0 |

Not run: `verify_mock.sh`, `verify_supervisor.sh` (nothing they use changed), and the robot.
