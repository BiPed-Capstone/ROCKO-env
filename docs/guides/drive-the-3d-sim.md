# Drive the 3D sim

Watch the simulated robot in a 3D window and drive it from the keyboard. What it is and is not:
[mujoco-plant.md](../architecture/mujoco-plant.md).

**Which machine:** a laptop with ROS 2 Jazzy on Ubuntu 24.04 (on Windows: WSL 2, and see [On Windows](#on-windows)). Not the Pi. The dev container can run the
simulation but has no display: use `--gif` there.

## Once

```bash
sudo apt install ros-jazzy-mujoco-vendor          # the physics, for the plugin
python3 -m venv --system-site-packages ~/mujoco-venv
~/mujoco-venv/bin/pip install mujoco==3.12.0      # the viewer; same version as the package above
```

Then build, from the workspace root (`ROS2_WS=$PWD ROCKO_SKIP_WIRINGPI=ON src/ROCKO-env/build_ros.sh`).

## Each time

Two terminals, in both first:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws/src/ROCKO-env
```

```bash
ros2 launch rocko_env rocko_sim.launch.py physics:=mujoco      # terminal 1
~/mujoco-venv/bin/python sim/mujoco_viewer.py                  # terminal 2
```

Success: a window shows the robot standing still. Click it, hold the up arrow, and it rolls forward; let go, and it stops.

| Hold | Does |
| --- | --- |
| up / down | forward / back, faster the longer you hold, up to 2 m/s (viewer option `--max-speed 1.0` changes it; the real gamepad stops at 0.5) |
| left / right | turn. Nothing corrects the turn, so the robot turns about a third less than asked ([H-14](../claude-analysis/balance-loop-findings.md#h-14--the-velocity-loops-drive-the-two-wheels-apart)) |
| R (press) | restart: the robot stands at the start again, at rest. Works after a fall and while driving |

Letting go, or clicking another window, sets the command to zero; the robot then slows at 0.35 m/s². The window lists the keys at the
top left and shows what is being asked for at the bottom left. Restart the viewer whenever you restart
the launch; it reads the scene once.

## On Windows

Run terminal 1 in WSL as above, but run the viewer with Windows' own Python (3.12 was used; `python --version`
shows yours). It needs no ROS. Once, in PowerShell:

```powershell
python -m venv $HOME\rocko-viewer
& $HOME\rocko-viewer\Scripts\python.exe -m pip install mujoco==3.12.0
```

Each time, with your own distro and user name in the path (`wsl -l` lists the distros):

```powershell
& $HOME\rocko-viewer\Scripts\python.exe \\wsl.localhost\Ubuntu-24.04\home\me\ros2_ws\src\ROCKO-env\sim\mujoco_viewer.py
```

The same window and keys. The viewer starts a helper in WSL that passes positions out and drive commands in
([viewer_link.py](../../sim/viewer_link.py)); it ends with the window. Measured on one PC in a 1700 x 950 window: 144 frames
a second (the monitor's limit), against 27 to 39 for the viewer inside WSL, where every picture has to be copied to Windows.

## Variations (add to the launch line)

| Add | For |
| --- | --- |
| `world:=bumps` | a 3 mm cable cover, a 6 mm threshold, a 5 deg ramp |
| `world:=terrain` | a 31 m course straight ahead: bumps of 5 to 20 mm, a washboard, bumps under one wheel, a ramp, hills. Higher hills to the left, cobbles to the right |
| `body_mass_kg:=4.5 com_height_m:=0.275` | a body like the CAD's |
| `floor_friction:=0.3` | a slippery floor |
| `impulse_time_s:=5.0 impulse_angular_velocity_deg_per_s:=100` | a push |

**How fast over the terrain?** With the CAD-like body, driven straight by a script (one run each, 2027-01-02): it finished the course
at 0.5 and 1.0 m/s, and fell on the 15 mm bump at 1.5 m/s and the 10 mm bump at 2 m/s. After a fall, press R.

All of them: `ros2 launch rocko_env rocko_sim.launch.py --show-args`.

- **A film instead of a window:** `~/mujoco-venv/bin/python sim/mujoco_viewer.py --gif run.gif --seconds 10`
- **The checks on 3D physics:** `SIM_PHYSICS=mujoco ./verify_sim.sh`, then the same with `scenarios`
- **The physics alone, no ROS running:** `tools/run_mujoco_plant_test.sh`

## What goes wrong

| You see | Why |
| --- | --- |
| `this build has no MuJoCo` | the apt package was installed after the build: build again |
| a jerky window on WSL | the viewer is running inside WSL: run it [on Windows](#on-windows). The simulation itself runs on time either way |
| `can't open file '\\wsl.localhost\...'` | the distro or folder in the path is wrong |
| the window freezes when you close it on Windows | known, now and then, cause not found. End `python` in the Task Manager; the simulation goes on |
| `The helper inside WSL ended` | the workspace is not built, or the repo is not at `<workspace>/src/<repo>` |
| the viewer waits for ever | terminal 1 is not running, or runs `physics:=planar`. On Windows also: terminal 1 has a `ROS_DOMAIN_ID` from `~/.bashrc`, which the viewer's helper does not read |
| `C3` or scenario `I` fails now and then on WSL | the system clock is being stepped (seen: -1.3 s about every 30 s, with `systemd-timesyncd` and Windows correcting it against each other). `sudo systemctl disable --now systemd-timesyncd` inside WSL stopped it |
