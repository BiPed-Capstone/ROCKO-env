#!/usr/bin/env python3
"""Watch and drive the 3D simulated robot (rocko_sim.launch.py physics:=mujoco).

  ros2 launch rocko_env rocko_sim.launch.py physics:=mujoco     # terminal 1
  python3 sim/mujoco_viewer.py                                  # terminal 2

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

SPEED_STEP_M_S = 0.05   # [m/s] per key press; the robot's default cap is 0.5 m/s (BalanceTeleop.py)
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

    if args.gif:
        os.environ.setdefault("MUJOCO_GL", "egl")  # draw without a display; read when mujoco is imported
    try:
        import mujoco
        import mujoco.viewer
    except ImportError as error:
        sys.exit(f"{error}\nInstall it as docs/guides/drive-the-3d-sim.md says.")
    import rclpy
    import rclpy.signals
    from geometry_msgs.msg import TwistStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64MultiArray, String

    # Ctrl-C then arrives as Python's KeyboardInterrupt instead of ending ROS under the running loop.
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node("mujoco_viewer")
    latest = {"scene": None, "pose": None}
    node.create_subscription(
        String, "sim/scene_xml", lambda m: latest.update(scene=m.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(
        Float64MultiArray, "sim/scene_pose", lambda m: latest.update(pose=m.data),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    print("waiting for the simulation (rocko_sim.launch.py physics:=mujoco) ...")
    while latest["scene"] is None or latest["pose"] is None:
        rclpy.spin_once(node, timeout_sec=0.5)
    model = mujoco.MjModel.from_xml_string(latest["scene"])
    data = mujoco.MjData(model)

    def update_pose():
        """Takes in everything that has arrived and places the robot where the last message says."""
        rclpy.spin_once(node, timeout_sec=0.005)
        data.qpos[:] = latest["pose"]
        mujoco.mj_forward(model, data)  # where every part is now; no time passes

    if args.gif:
        record_gif(mujoco, model, data, update_pose, args.gif, args.seconds)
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
        print(f"speed {drive['speed']:+.2f} m/s, turn {drive['turn']:+.2f}")

    publisher = node.create_publisher(TwistStamped, "diffbot_base_controller/cmd_vel", 10)

    def send_command():
        message = TwistStamped()
        message.header.stamp = node.get_clock().now().to_msg()
        message.twist.linear.x = drive["speed"]
        message.twist.angular.z = drive["turn"]
        publisher.publish(message)

    node.create_timer(1.0 / COMMAND_RATE_HZ, send_command)
    print(__doc__.split("\n\n")[2])
    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING  # follow the robot; the mouse still orbits
        viewer.cam.trackbodyid = model.body("base_link").id
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.8, 135, -18
        while viewer.is_running():
            with viewer.lock():
                update_pose()
            viewer.sync()


def record_gif(mujoco, model, data, update_pose, path, seconds):
    from PIL import Image
    renderer = mujoco.Renderer(model, height=360, width=480)
    frames = []
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        update_pose()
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
