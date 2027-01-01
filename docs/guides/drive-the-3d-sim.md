# Drive the 3D sim

Watch the simulated robot in a 3D window and drive it from the keyboard. What it is and is not:
[mujoco-plant.md](../architecture/mujoco-plant.md).

**Which machine:** a laptop with ROS 2 Jazzy on Ubuntu 24.04 (on Windows: WSL 2). Not the Pi. The dev container can run the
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

Success: a window shows the robot standing still. Click it, press the up arrow twice, and it rolls forward.

| Key | Does |
| --- | --- |
| up / down | 0.05 m/s faster / slower |
| left / right | turn. **Today the robot then keeps spinning** ([H-14](../claude-analysis/balance-loop-findings.md#h-14--the-velocity-loops-drive-the-two-wheels-apart)): press space, close the window, restart both terminals |
| space | command zero |

Press space before closing the window: closing it while driving is a sudden stop. Restart the viewer whenever you restart
the launch; it reads the scene once.

## Variations (add to the launch line)

| Add | For |
| --- | --- |
| `world:=bumps` | a 3 mm cable cover, a 6 mm threshold, a 5 deg ramp |
| `body_mass_kg:=4.5 com_height_m:=0.275` | a body like the CAD's |
| `floor_friction:=0.3` | a slippery floor |
| `impulse_time_s:=5.0 impulse_angular_velocity_deg_per_s:=100` | a push |

All of them: `ros2 launch rocko_env rocko_sim.launch.py --show-args`.

- **A film instead of a window:** `~/mujoco-venv/bin/python sim/mujoco_viewer.py --gif run.gif --seconds 10`
- **The checks on 3D physics:** `SIM_PHYSICS=mujoco ./verify_sim.sh`, then the same with `scenarios`
- **The physics alone, no ROS running:** `tools/run_mujoco_plant_test.sh`

## What goes wrong

| You see | Why |
| --- | --- |
| `this build has no MuJoCo` | the apt package was installed after the build: build again |
| the viewer waits for ever | terminal 1 is not running, or runs `physics:=planar` |
| `C3` or scenario `I` fails now and then on WSL | the system clock is being stepped (seen: -1.3 s about every 30 s, with `systemd-timesyncd` and Windows correcting it against each other). `sudo systemctl disable --now systemd-timesyncd` inside WSL stopped it |
