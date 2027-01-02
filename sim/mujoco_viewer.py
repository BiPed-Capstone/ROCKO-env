#!/usr/bin/env python3
"""Watch and drive the 3D simulated robot (rocko_sim.launch.py physics:=mujoco).

  ros2 launch rocko_env rocko_sim.launch.py physics:=mujoco     # terminal 1
  python3 sim/mujoco_viewer.py                                  # terminal 2

On Windows with the simulation in WSL, run this same file with Windows' Python: it draws much more smoothly
there (docs/guides/drive-the-3d-sim.md).

Click the window, then hold:  up/down arrow = forward/back   left/right arrow = turn     R = restart
The longer you hold, the faster it gets, up to 2 m/s (change it with --max-speed). Let go and the command is
zero at once; the robot then slows down at DiffDriveController's own rate: 7 m from 2 m/s.

The drive command goes where the gamepad's would (diffbot_base_controller/cmd_vel), so the ramp, the
watchdog and the whole cascade are in the loop. This window only draws: the physics runs in the
ros2_control plugin, and a slow viewer cannot disturb it. (So MuJoCo's own mouse-drag "perturb" does nothing
here, and neither does its pause.) Closing the window with a key held is a sudden stop (the 0.2 s watchdog).

  --gif out.gif --seconds 10     no window: record a short film instead (works without a display)

Needs the mujoco Python package, the same version as the ROS one (docs/guides/drive-the-3d-sim.md).
"""

import argparse
import os
import sys
import threading
import time

from viewer_link import PipeLink, RosLink

# How a held arrow key builds up, per second, and its limit. The speed limit is for the simulation only: the real
# robot is driven by the gamepad, which stops at 0.5 m/s by default (BalanceTeleop.py). The turn limit is the gamepad's.
SPEED_PER_S, MAX_SPEED_M_S = 0.35, 2.0   # [m/s]; DiffDriveController's own ramp is 0.35 m/s^2 too
TURN_PER_S, MAX_TURN = 0.35, 0.35        # angular.z. DiffDriveController.py uses it as the wheels'
                                         #   speed difference from the middle [m/s], + = left
# The list in the window's corner: keys, and what they do
CONTROLS = ("Up / Down\nLeft / Right\nR\nLeft drag\nRight drag\nScroll\nTab, Shift+Tab",
            "hold: forward / back\nhold: turn\nrestart\norbit the camera\nmove the camera\nzoom\nhide the side panels")
FALLEN_UP = 0.82        # cos(35 deg): leaning more than this, the tipover cutoff has stopped the wheels
COMMAND_RATE_HZ = 20    # well inside the 0.2 s teleop watchdog
GIF_RATE_HZ = 20


def held(value, direction, per_s, limit, dt):
    """The next command for one pair of keys. direction: +1 or -1 while a key is held, 0 when none is."""
    if direction == 0:
        return 0.0
    if value * direction < 0:
        value = 0.0  # straight from one key to the other: start again from zero
    return max(-limit, min(limit, value + direction * per_s * dt))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gif", help="record to this file instead of opening a window")
    parser.add_argument("--seconds", type=float, default=10.0, help="length of the --gif")
    parser.add_argument("--max-speed", type=float, default=MAX_SPEED_M_S, help="[m/s], default %(default)s")
    args = parser.parse_args()
    if not 0 < args.max_speed <= 5:
        parser.error("--max-speed must be above 0 and at most 5 m/s (about where the wheels run out of speed)")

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

    import glfw  # the window library MuJoCo's viewer uses; installed with it

    # The viewer reports key presses but not releases. Its callback runs in the window's own thread, so the
    # first press tells us which window it is, and GLFW then says which keys are down. GLFW also releases
    # every key when the window loses focus, so switching windows stops the robot.
    # Known gap: if only the window's thread freezes while a key is down, that key stays down for us and the
    # command goes on. This drives a simulation only (it needs the scene the simulator sends).
    window = []

    restart_asked = threading.Event()

    def on_key(key):
        if not window:
            window.append(glfw.get_current_context())
        if key == glfw.KEY_R:
            restart_asked.set()

    def direction(plus_key, minus_key):
        if not window:
            return 0
        return ((glfw.get_key(window[0], plus_key) == glfw.PRESS)
                - (glfw.get_key(window[0], minus_key) == glfw.PRESS))

    # When the window closes, MuJoCo's window thread deletes the viewer at once, even while the loop below is
    # using it: 1 close in 12 crashed. So that thread waits here until the loop has let go.
    # Known issue: on Windows the window sometimes freezes on closing instead (4 of 40 tries). Cause not found;
    # end it from the Task Manager. The simulation is not affected.
    # (_Simulate is MuJoCo's own, not public: look here first after changing the mujoco version.)
    loop_done, window_gone = threading.Event(), threading.Event()
    delete_viewer = mujoco.viewer._Simulate.destroy

    def delete_viewer_later(simulate):
        loop_done.wait()
        delete_viewer(simulate)
        window_gone.set()

    mujoco.viewer._Simulate.destroy = delete_viewer_later

    grid = mujoco.mjtGridPos
    speed = turn = 0.0
    print(__doc__.split("\n\n")[3])
    try:
        with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING  # follow the robot; the mouse still orbits
            viewer.cam.trackbodyid = model.body("base_link").id
            viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.8, 135, -18
            next_command = last_command = time.monotonic()
            while viewer.is_running() and not link.closed:
                if link.receive(0.02):  # waits with the window unlocked, so waiting never holds up drawing
                    with viewer.lock():
                        place_robot()
                    viewer.sync()
                if time.monotonic() >= next_command:
                    now = time.monotonic()
                    dt = min(now - last_command, 0.1)
                    last_command = now
                    if not viewer.is_running():
                        break  # closed while we waited: its keys can no longer be read
                    if restart_asked.is_set():
                        restart_asked.clear()
                        speed = turn = 0.0
                        link.restart()
                    speed = held(speed, direction(glfw.KEY_UP, glfw.KEY_DOWN), SPEED_PER_S, args.max_speed, dt)
                    turn = held(turn, direction(glfw.KEY_LEFT, glfw.KEY_RIGHT), TURN_PER_S, MAX_TURN, dt)
                    link.send(speed, turn)
                    texts = [
                        (None, grid.mjGRID_TOPLEFT, *CONTROLS),
                        (None, grid.mjGRID_BOTTOMLEFT, "Asked speed\nAsked turn", f"{speed:+.2f} m/s\n{turn:+.2f}")]
                    if data.body("base_link").xmat[8] < FALLEN_UP:
                        texts.append((mujoco.mjtFontScale.mjFONTSCALE_200, grid.mjGRID_TOP, "FALLEN: press R", ""))
                    viewer.set_texts(texts)
                    next_command = now + 1.0 / COMMAND_RATE_HZ
    finally:
        loop_done.set()
        window_gone.wait(3.0)  # leaving while the window is being deleted would crash too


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
