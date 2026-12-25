#!/usr/bin/env python3
"""Watch a balance-mode test on the stand, and disable the robot at once if a wheel misbehaves.

On the Pi (it needs the robot's ROS network, so run it through rocko_run.sh, without sudo in front):

    pi/rocko_run.sh python3 tools/stand_test_watch.py            # watch until Ctrl-C
    pi/rocko_run.sh python3 tools/stand_test_watch.py --dry-run  # call disable once, time the answer, exit

Anywhere, no ROS needed:

    python3 tools/stand_test_watch.py --self-test

It can only DISABLE. It never enables the motors: a person does that, with LB + RB on the gamepad.

It is for WHEELS OFF THE GROUND, sticks untouched. Why the limits are what they are (proposal 0017): the target
lean is clamped to +-5 deg and the pitch loop commands 10 rad/s per degree of (target - pitch), so
  - the wheel speed must lie between SPEED_PER_DEG x (-5 - pitch) and SPEED_PER_DEG x (+5 - pitch); clearly outside
    is a runaway;
  - past 5 deg of real lean, the lean alone decides the direction. Pitch goes DOWN when the robot leans forward,
    and positive wheel speed is forward, so the two must have opposite signs.
"""
import argparse
import signal
import sys
import time

TARGET_LEAN_CLAMP_DEG = 5.0  # u_clamp in rocko_controllers.yaml
SPEED_PER_DEG = 0.6          # [m/s per deg] p = 10 rad/s per deg x 0.06 m wheel radius: the speed the pitch loop asks for
SPEED_MARGIN = 1.0           # [m/s] allowed outside that range, and always allowed either way
RUNAWAY_S = 0.3              # [s] outside the range for this long trips
PITCH_MEMORY_S = 1.0         # [s] allow what any pitch this recent allowed: a free wheel needs time to slow down
WRONG_WAY_PITCH_DEG = 7.0    # [deg] clearly past the 5 deg clamp
WRONG_WAY_SPEED = 0.5        # [m/s] slower than this has no clear direction
WRONG_WAY_S = 1.0            # [s] time a wheel gets to reverse after the lean passes WRONG_WAY_PITCH_DEG
MAX_PITCH_DEG = 25.0         # [deg] before the tipover cutoff (35)
STALE_S = 0.5                # [s] without a fresh sample while enabled: we are blind, so stop
MAX_ENABLED_S = 15.0         # [s] the test needs about 10
ASK_AGAIN_S = 0.1            # [s] repeat the disable request this often until the supervisor reports disabled
CUT_POWER_S = 1.0            # [s] still enabled this long after a trip: tell the person to cut power
STATE_STALE_S = 2.0          # [s] /rocko/state comes twice a second; without it no rule can run
COAST_S = 2.0                # [s] a free wheel gets this long to stop after "disabled"; then warn as well


class Limits:
    """The trip rules. check() takes one sample and returns the reason to disable, or None."""

    def __init__(self):
        self.enabled_since = None
        self.reset()

    def reset(self):
        self.pitches = []       # (time [s], pitch [deg]) of the last PITCH_MEMORY_S
        self.bad_since = {}     # (rule, wheel) -> time [s] the rule was first broken without a break since

    def set_enabled(self, enabled, now):
        if enabled and self.enabled_since is None:
            self.reset()
            self.enabled_since = now
        elif not enabled:
            self.enabled_since = None

    def _held(self, key, broken, now, limit_s):
        if not broken:
            self.bad_since.pop(key, None)
            return False
        return now - self.bad_since.setdefault(key, now) >= limit_s

    def check(self, now, pitch_deg, speeds_m_s):
        if self.enabled_since is None:
            return None
        if now - self.enabled_since > MAX_ENABLED_S:
            return f"enabled for {MAX_ENABLED_S:g} s, test time is over"
        # "not <=" rather than ">" so that a NaN trips too.
        if not abs(pitch_deg) <= MAX_PITCH_DEG:
            return f"pitch {pitch_deg:+.1f} deg is past {MAX_PITCH_DEG:g}"
        self.pitches = [(t, p) for t, p in self.pitches if now - t <= PITCH_MEMORY_S] + [(now, pitch_deg)]
        recent = [p for _, p in self.pitches]
        lowest = min(0.0, SPEED_PER_DEG * (-TARGET_LEAN_CLAMP_DEG - max(recent))) - SPEED_MARGIN
        highest = max(0.0, SPEED_PER_DEG * (TARGET_LEAN_CLAMP_DEG - min(recent))) + SPEED_MARGIN
        for wheel, speed in speeds_m_s.items():
            if self._held(("runaway", wheel), not lowest <= speed <= highest, now, RUNAWAY_S):
                return f"{wheel} wheel ran away: {speed:+.2f} m/s, allowed {lowest:+.1f} to {highest:+.1f}"
            wrong_way = (abs(pitch_deg) > WRONG_WAY_PITCH_DEG and abs(speed) > WRONG_WAY_SPEED
                         and (speed > 0) == (pitch_deg > 0))
            if self._held(("wrong way", wheel), wrong_way, now, WRONG_WAY_S):
                return f"{wheel} wheel drives against the lean: {speed:+.2f} m/s at pitch {pitch_deg:+.1f} deg"
        return None


def self_test():
    """Feed made-up runs at 100 Hz; each says whether it must trip, and on what."""
    def run(pitch, speed, seconds):  # pitch, speed: functions of time [s]
        limits = Limits()
        limits.set_enabled(True, 0.0)
        for i in range(int(seconds * 100)):
            t = i / 100
            why = limits.check(t, pitch(t), {"left": speed(t), "right": 0.0})
            if why:
                return t, why
        return None, "no trip"
    balanced, forward, back = (lambda t: 0.0), (lambda t: -9.0), (lambda t: 9.0)
    cases = [
        ("balanced (pitch 0), 2.6 m/s", balanced, lambda t: 2.6, 10, "no trip"),
        ("balanced, full speed", balanced, lambda t: 5.2, 10, "ran away"),
        ("leans forward, wheels forward at full speed", forward, lambda t: 5.2, 10, "no trip"),
        ("leans forward, wheels slowly backward", forward, lambda t: -0.8, 10, "against the lean"),
        ("leans forward, wheels backward at full speed", forward, lambda t: -5.2, 10, "ran away"),
        ("leans back 3 deg, wheels forward at full speed", lambda t: 3.0, lambda t: 5.2, 10, "ran away"),
        ("leans back 5 deg, wheels forward at full speed", lambda t: 5.0, lambda t: 5.2, 10, "ran away"),
        ("leans back, wheels backward", back, lambda t: -5.2, 10, "no trip"),
        ("leans back, wheels forward", back, lambda t: 0.8, 10, "against the lean"),
        ("leans back at 2 s, wheels reverse 0.6 s later", lambda t: 0.0 if t < 2 else 9.0,
         lambda t: 2.5 if t < 2.6 else -4.0, 10, "no trip"),
        ("back to pitch 0 after a lean, wheels slow in 0.5 s", lambda t: -9.0 if t < 3 else 0.0,
         lambda t: 5.2 if t < 3.5 else 2.6, 10, "no trip"),
        ("pitch 26 deg", lambda t: 26.0, lambda t: 0.0, 10, "is past"),
        ("pitch is NaN", lambda t: float("nan"), lambda t: 0.0, 10, "is past"),
        ("left enabled", balanced, lambda t: 0.0, 20, "time is over"),
    ]
    failed = 0
    for name, pitch, speed, seconds, expected in cases:
        t, why = run(pitch, speed, seconds)
        ok = expected in why
        failed += not ok
        print(f"{'ok  ' if ok else 'FAIL'} {name}: {why}" + (f" (after {t:.2f} s)" if t is not None else ""))
    return 1 if failed else 0


def watch(dry_run):
    import rclpy
    from control_msgs.msg import DynamicJointState
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rocko_interfaces.msg import RobotState
    from rocko_interfaces.srv import SetEnabled

    # Ctrl-C, kill and a dropped ssh connection all end in the `finally` below, which disables the robot first.
    def stop(signum, frame):
        raise KeyboardInterrupt
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("stand_test_watch")
    limits = Limits()
    seen = {"enabled": None, "sample_at": None, "tripped_at": None, "asked_at": 0.0, "printed_at": 0.0,
            "warned_at": 0.0, "disabled_at": None, "state_at": None}
    client = node.create_client(SetEnabled, "/rocko/set_enabled")

    def say(text):
        print(f"{time.strftime('%H:%M:%S')} {text}", flush=True)

    def disable():
        return client.call_async(SetEnabled.Request(enabled=False, source="stand_test_watch"))

    def warn(now, text):
        if now - seen["warned_at"] > 0.5:  # its own clock: the status line must not silence it
            seen["warned_at"] = now
            say(text)

    def trip(why):
        now = time.monotonic()
        if seen["tripped_at"] is None:
            seen["tripped_at"] = now
            say(f"TRIP: {why}. Disabling.")
        if now - seen["asked_at"] > ASK_AGAIN_S:
            seen["asked_at"] = now
            disable()
        if now - seen["tripped_at"] > CUT_POWER_S:
            warn(now, "STILL ENABLED: CUT POWER")

    def on_state(msg):
        now = seen["state_at"] = time.monotonic()
        if msg.enabled != seen["enabled"]:
            say(f"{'ENABLED' if msg.enabled else 'disabled'} (mode {msg.mode}, phase {msg.phase}, by {msg.last_source})")
            if not msg.enabled:
                seen["tripped_at"] = None
                seen["disabled_at"] = now
        seen["enabled"] = msg.enabled
        limits.set_enabled(msg.enabled, now)

    def on_sample(msg):
        now = time.monotonic()
        value = {(joint, name): v for joint, values in zip(msg.joint_names, msg.interface_values)
                 for name, v in zip(values.interface_names, values.values)}
        pitch = value.get(("left_wheel_joint", "pitch"))
        speeds = {side: value.get((f"{side}_wheel_joint", "velocity")) for side in ("left", "right")}
        if pitch is None or None in speeds.values():
            return  # tank mode has no pitch. Not counted as a sample, so check_blind() trips if enabled
        seen["sample_at"] = now
        why = limits.check(now, pitch, speeds)
        if why or seen["tripped_at"] is not None:
            trip(why or "")
        # The supervisor says "disabled" before the controllers are confirmed off, so look at the wheels too.
        turning = max(abs(speed) for speed in speeds.values()) > WRONG_WAY_SPEED
        if seen["enabled"] is False and turning and now - seen["disabled_at"] > COAST_S:
            warn(now, "DISABLED BUT A WHEEL STILL TURNS: CUT POWER")
        if now - seen["printed_at"] > (0.25 if seen["enabled"] else 1.0):
            seen["printed_at"] = now
            say(f"pitch {pitch:+6.2f} deg   left {speeds['left']:+5.2f}   right {speeds['right']:+5.2f} m/s")

    def check_blind():
        now = time.monotonic()
        started = limits.enabled_since
        if started is not None and now - max(started, seen["sample_at"] or 0.0) > STALE_S:
            trip(f"no sample for {STALE_S:g} s")
        if now - (seen["state_at"] or now) > STATE_STALE_S:
            warn(now, "NO ROBOT STATE, the watcher is blind: disable with LB + RB")
            disable()

    if not client.wait_for_service(timeout_sec=10.0):
        sys.exit("stand_test_watch: no /rocko/set_enabled service: is rocko.service running?")
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(RobotState, "/rocko/state", on_state, latched)
    node.create_subscription(DynamicJointState, "/dynamic_joint_states", on_sample, newest)
    node.create_timer(0.1, check_blind)
    if dry_run:
        started = time.monotonic()
        answer = disable()
        rclpy.spin_until_future_complete(node, answer, timeout_sec=5.0)
        if answer.result() is None:
            sys.exit("stand_test_watch: the supervisor did not answer the disable request")
        say(f"disable answered in {1000 * (time.monotonic() - started):.0f} ms: {answer.result().message}")
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if seen["sample_at"] is None or seen["enabled"] is None:
            sys.exit("stand_test_watch: no samples or no robot state arrived")
        return
    deadline = time.monotonic() + 5.0
    while seen["enabled"] is None:
        if time.monotonic() > deadline:
            sys.exit("stand_test_watch: no /rocko/state arrived, so it cannot know when the robot is enabled")
        rclpy.spin_once(node, timeout_sec=0.1)
    say("watching; Ctrl-C disables the robot and stops")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        answer = disable()  # never leave an enabled robot unwatched
        rclpy.spin_until_future_complete(node, answer, timeout_sec=2.0)
        said = answer.result().message if answer.done() else "NO ANSWER: disable with LB + RB"
        # The connection may be gone, so printing must not be able to stop the disable above.
        say(f"stopping; disable: {said}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--self-test", action="store_true", help="check the trip rules on made-up runs, without ROS")
    parser.add_argument("--dry-run", action="store_true", help="call disable once, show 3 s of samples, exit")
    args = parser.parse_args()
    sys.exit(self_test() if args.self_test else watch(args.dry_run))
