#!/usr/bin/env python3
"""How mujoco_viewer.py talks to the simulation. Two ways, with the same six names
(scene, pose, closed, receive(), send(), restart()):

  RosLink   over ROS topics. Linux, where ROS is installed.
  PipeLink  for a viewer running on Windows, where ROS is not installed. It starts THIS file inside WSL as a
            helper and talks to it through the helper's input and output, one JSON object per line:
                helper -> viewer   {"scene": "<mujoco ...>"} once, then {"pose": [...]} for every new pose
                viewer -> helper   {"speed": m/s, "turn": m/s}, or {"restart": true}
            Only these few numbers cross from WSL to Windows, not pictures, so Windows draws at full speed.

If the viewer's process ends or stops sending, drive commands stop, and DiffDriveController's 0.2 s watchdog
stops the robot. The helper never repeats a command, and passes on only the newest.
"""

import json
import subprocess
import sys
import threading
import time
from pathlib import Path


class RosLink:
    def __init__(self):
        import rclpy
        import rclpy.signals
        from geometry_msgs.msg import TwistStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Empty, Float64MultiArray, String

        self.scene = None   # the scene as MuJoCo XML text
        self.pose = None    # MuJoCo's qpos: where every joint is
        self.closed = False
        self._rclpy, self._twist = rclpy, TwistStamped
        # Ctrl-C then arrives as Python's KeyboardInterrupt instead of ending ROS under the running loop.
        rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self._node = rclpy.create_node("mujoco_viewer")
        self._node.create_subscription(
            String, "sim/scene_xml", lambda m: setattr(self, "scene", m.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._node.create_subscription(
            Float64MultiArray, "sim/scene_pose", lambda m: setattr(self, "pose", list(m.data)),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._publisher = self._node.create_publisher(TwistStamped, "diffbot_base_controller/cmd_vel", 10)
        self._empty = Empty
        self._restart = self._node.create_publisher(Empty, "sim/restart", 1)
        self._rearm = self._node.create_publisher(Empty, "/tipover_rearm", 1)
        self._restarted_at = None  # while a restart is going on: when it was asked for

    def receive(self, wait_s):
        """Wait up to wait_s for a new pose. True if one came."""
        before = self.pose
        end = time.monotonic() + wait_s
        while self.pose is before and time.monotonic() < end:
            self._rclpy.spin_once(self._node, timeout_sec=max(0.0, end - time.monotonic()))
        return self.pose is not before

    def restart(self):
        """Stand the simulated robot up at the start. SimPlant then holds it for 0.5 s; send() does the rest."""
        self._restart.publish(self._empty())
        self._restarted_at = time.monotonic()
        self._rearmed = False

    def send(self, speed, turn):
        if self._restarted_at is not None:
            # Drive commands stop for 0.4 s: DiffDriveController's 0.2 s watchdog then drops the old speed at once.
            # Without that it would ramp down from it, and the restarted robot would shoot off.
            age = time.monotonic() - self._restarted_at
            if age > 0.2 and not self._rearmed:
                self._rearm.publish(self._empty())  # the robot is upright again: the tipover cutoff accepts it
                self._rearmed = True
            if age < 0.4:
                return
            self._restarted_at = None
        message = self._twist()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.twist.linear.x = float(speed)
        message.twist.angular.z = float(turn)
        self._publisher.publish(message)


class PipeLink:
    def __init__(self):
        # This file's own Windows path says where it lives in WSL:
        #   \\wsl.localhost\<distro>\home\me\ros2_ws\src\ROCKO-env\sim\viewer_link.py
        here = Path(__file__).absolute()
        share = here.drive.strip("\\").split("\\")
        if len(share) != 2 or share[0].lower() not in ("wsl.localhost", "wsl$"):
            sys.exit(f"On Windows, run the copy of this script that is inside WSL (\\\\wsl.localhost\\...), not {here}")
        script = "/" + "/".join(here.parts[1:])
        workspace = "/" + "/".join(here.parts[1:-4])  # above src/ROCKO-env/sim/viewer_link.py
        self.scene = None
        self.pose = None
        self.closed = False
        self._new_pose = threading.Event()
        self._helper = subprocess.Popen(
            ["wsl", "-d", share[1], "-e", "bash", "-c", 'source "$0/install/setup.bash" && exec python3 -u "$1"',
             workspace, script],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding="utf-8", bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            for line in self._helper.stdout:
                if not line.startswith("{"):
                    print("from WSL:", line.rstrip())  # not ours, such as an echo in a setup file
                    continue
                message = json.loads(line)
                self.scene = message.get("scene", self.scene)
                if "pose" in message:
                    self.pose = message["pose"]
                    self._new_pose.set()
        finally:
            self.closed = True  # the helper has ended, or said something we cannot read

    def receive(self, wait_s):
        """Wait up to wait_s for a new pose. True if one came."""
        came = self._new_pose.wait(wait_s)
        self._new_pose.clear()
        return came

    def send(self, speed, turn):
        self._write({"speed": speed, "turn": turn})

    def restart(self):
        self._write({"restart": True})

    def _write(self, message):
        try:
            self._helper.stdin.write(json.dumps(message) + "\n")
        except OSError:
            self.closed = True


def helper():
    """Runs inside WSL for a PipeLink. Ends when the viewer does, which closes its end of the pipe."""
    link = RosLink()
    newest = []  # the viewer's newest command, until it is published
    restart_asked = threading.Event()
    viewer_gone = threading.Event()

    def read_commands():
        try:
            for line in sys.stdin:
                message = json.loads(line)
                if "restart" in message:
                    restart_asked.set()
                else:
                    newest[:] = [message]
        finally:
            viewer_gone.set()

    threading.Thread(target=read_commands, daemon=True).start()
    scene_sent = False
    while not viewer_gone.is_set():
        new_pose = link.receive(0.01)
        if link.scene is not None and not scene_sent:
            print(json.dumps({"scene": link.scene}))
            scene_sent = True
        if new_pose:
            print(json.dumps({"pose": link.pose}))
        if restart_asked.is_set():
            restart_asked.clear()
            link.restart()
        if newest and not viewer_gone.is_set():
            link.send(**newest.pop())


if __name__ == "__main__":
    try:
        helper()
    except (KeyboardInterrupt, BrokenPipeError):
        pass  # the viewer was closed
