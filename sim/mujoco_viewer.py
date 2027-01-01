#!/usr/bin/env python3
"""Watch and drive the 3D simulated robot (rocko_sim.launch.py physics:=mujoco).

  ros2 launch rocko_env rocko_sim.launch.py physics:=mujoco     # terminal 1
  python3 sim/mujoco_viewer.py                                  # terminal 2

On Windows with the simulation in WSL, run this same file with Windows' Python: it draws much more smoothly
there (docs/guides/drive-the-3d-sim.md).

Click the window, then:  up/down arrow = faster/slower   left/right arrow = turn   space = stop
The drive command goes where the gamepad's would (diffbot_base_controller/cmd_vel), so the ramp, the
watchdog and the whole cascade are in the loop. This window only draws: the physics runs in the
ros2_control plugin, and a slow viewer cannot disturb it. But it is also what
drives: closing it on the move is a sudden stop (the 0.2 s watchdog), so press space first. (So MuJoCo's own
mouse-drag "perturb" does nothing here, and neither does its pause.)

  --gif out.gif --seconds 10     no window: record a short film instead (works without a display)

Needs the mujoco Python package, the same version as the ROS one (docs/guides/drive-the-3d-sim.md).
"""

import argparse
import os
import sys
import time

from viewer_link import PipeLink, RosLink

SPEED_STEP_M_S = 0.1    # [m/s] per key press; the robot's default cap is 0.5 m/s (BalanceTeleop.py)
MAX_SPEED_M_S = 0.5
TURN_STEP = 0.05        # angular.z per key press. DiffDriveController.py uses it as the wheels'
MAX_TURN = 0.5          #   speed difference from the middle [m/s], + = left
COMMAND_RATE_HZ = 20    # well inside the 0.2 s teleop watchdog
GIF_RATE_HZ = 20
KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP, KEY_SPACE = 262, 263, 264, 265, 32  # GLFW key codes


def clamp(value, limit):
    return max(-limit, min(limit, value))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gif", help="record to this file instead of opening a window")
    parser.add_argument("--seconds", type=float, default=10.0, help="length of the --gif")
    args = parser.parse_args()

    # Both are read when mujoco is imported.
    if args.gif:
        if sys.platform != "win32":
            os.environ.setdefault("MUJOCO_GL", "egl")  # draw without a display
    elif os.path.exists("/dev/dxg"):
        # On WSL: draw with the graphics card. Left alone, Ubuntu 24.04 draws on the
        # processor there and keeps about six cores busy. (Frames per second stay about the same.)
        os.environ.setdefault("GALLIUM_DRIVER", "d3d12")
    try:
        import mujoco
        import mujoco.viewer
    except ImportError as error:
        sys.exit(f"{error}\nInstall it as docs/guides/drive-the-3d-sim.md says.")
    # On Windows ROS runs inside WSL, so a helper there does the ROS part.
    link = PipeLink() if sys.platform == "win32" else RosLink()

    print("waiting for the simulation (rocko_sim.launch.py physics:=mujoco) ...", flush=True)
    while link.scene is None or link.pose is None:
        if link.closed:
            sys.exit("The helper inside WSL ended; its message is above.")
        link.receive(0.5)
    model = mujoco.MjModel.from_xml_string(link.scene)
    data = mujoco.MjData(model)

    def place_robot():
        """Put the robot where the latest pose says. No time passes: the physics runs elsewhere."""
        data.qpos[:] = link.pose
        mujoco.mj_forward(model, data)

    if args.gif:
        record_gif(mujoco, model, data, link, place_robot, args.gif, args.seconds)
        return

    drive = {"speed": 0.0, "turn": 0.0}

    def on_key(key):
        if key in (KEY_UP, KEY_DOWN):
            step = SPEED_STEP_M_S if key == KEY_UP else -SPEED_STEP_M_S
            drive["speed"] = clamp(drive["speed"] + step, MAX_SPEED_M_S)
        elif key in (KEY_LEFT, KEY_RIGHT):
            drive["turn"] = clamp(drive["turn"] + (TURN_STEP if key == KEY_LEFT else -TURN_STEP), MAX_TURN)
        elif key == KEY_SPACE:
            drive.update(speed=0.0, turn=0.0)
        else:
            return
        print(f"speed {drive['speed']:+.2f} m/s, turn {drive['turn']:+.2f}", flush=True)

    print(__doc__.split("\n\n")[3])
    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING  # follow the robot; the mouse still orbits
        viewer.cam.trackbodyid = model.body("base_link").id
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.8, 135, -18
        next_command = 0.0
        while viewer.is_running() and not link.closed:
            if link.receive(0.02):  # waits with the window unlocked, so waiting never holds up drawing
                with viewer.lock():
                    place_robot()
                viewer.sync()
            if time.monotonic() >= next_command:
                link.send(**drive)
                next_command = time.monotonic() + 1.0 / COMMAND_RATE_HZ


def record_gif(mujoco, model, data, link, place_robot, path, seconds):
    from PIL import Image
    renderer = mujoco.Renderer(model, height=360, width=480)
    frames = []
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        link.receive(0.02)
        place_robot()
        if time.monotonic() - start >= len(frames) / GIF_RATE_HZ:
            renderer.update_scene(data, camera="follow")
            frames.append(Image.fromarray(renderer.render()))
    renderer.close()
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=1000 // GIF_RATE_HZ, loop=0)
    print(f"wrote {path}: {len(frames)} frames")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass  # Ctrl-C is a normal way to stop
