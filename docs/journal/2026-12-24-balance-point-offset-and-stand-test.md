# The balance point read -8.1 deg: move pitch 0 there, then run proposal 0017's stand test

- **Date / commit:** 2026-12-24, built on `6fbca5f` (this entry is added by the commit that makes the change)
- **Branch:** `ai-forward`
- **Environment:** the robot's Pi over `ssh rocko`, the owner at the robot and permitting the robot steps; the agent
  never enables the motors

## Check again

**Read the level pitch and the balance-point pitch again the next time the Pi restarts, and whenever balancing acts
strangely** (the owner's instruction). Expected with the offset below: level about **+4.7 deg**, balance point about
**0**. If they differ by more than about 1 deg, the sensor's zero has moved again: write both down before changing
anything.

## Goal and success criteria

1. Read pitch level and at the balance point, motors disabled; stop if the balance point is near 10 deg.
2. Make the balance point read about 0, and see it on the robot.
3. Run the stand test, recorded, with a watcher that disables the robot if a wheel misbehaves.

## What was measured (robot, disabled)

| Position | Pitch, offset -2.5 | Without the offset |
| --- | --- | --- |
| braced, level by a bubble level | -3.44 deg, constant for 7 s | -0.94 deg |
| balanced by hand over the axle | -8.12 deg, constant for 8 s | -5.62 deg |

Pitch goes down leaning forward, so the balance point is about 4.7 deg **forward of level**.

**The finding: the level reading moved.** On 2026-11-25 level read +10.1 deg with offset +7.6, so -2.5 should have made
it 0 ([journal](2026-11-25-level-pitch-offset-and-lean-clamp.md)). It read -3.44. The owner has not touched the sensor or
its mounting since. Not explained; candidates are the BNO055's own calibration, which can differ between power-ups, and
a different "level" on 2026-11-25. The owner's decision: assume the sensor is correct for now, and move on.

## What changed, and why

- `pitch_offset_deg` -2.5 -> **5.6** (`rocko.ros2_control.xacro`): -2.5 + 8.125. The target lean is clamped to +-5 deg
  around pitch 0, and enabling is allowed within 10 deg of it. With the balance point at -8.1 the target could never
  reach it, so the wheels would always have been driven forward there. The +-5, 10 and 35 deg limits are unchanged, but
  are now centred on the balance point.
- `tools/stand_test_watch.py`: runs on the Pi, prints pitch and wheel speeds, and disables on a runaway wheel, a wheel
  driving against the lean, too much lean, lost samples or too much time, and whenever it stops for any reason. The
  limits, with reasons, are at the top of the file. It has no way to enable.

## Verification

| Tier | Command | Result |
| --- | --- | --- |
| host | `tools/run_ladder.sh --host` | PASS |
| host | `python3 tools/stand_test_watch.py --self-test` | every made-up run trips, or does not, as it should |
| container | the watcher against a throwaway fake robot (not kept) | trips on a runaway; prints CUT POWER when the disable is ignored; disables when it gets SIGHUP |
| 0 | `verify_urdf.sh` | PASS |
| 1 | `build_ros.sh` | exit 0 (no motor plugin in the container) |
| 2 | `verify_mock.sh` | exit 0; wiring only |
| 3 | simulation | not run: the simulation does not use `pitch_offset_deg` |

Review (realtime, ros2-control, explainability; one round). Fixed: the CUT POWER warning could never print while samples
flowed; the runaway rule was blind from 2 to 7 deg of lean; the watcher left the robot enabled if it died or ssh dropped;
it crashed in tank mode; it trusted "disabled" without looking at the wheels; stale "level reads 0" text; 0017 said to
hold the robot level, now at the balance point. Declined: waiting for each controller to report `inactive`, because the
wheel speed is checked instead.

## Not verified

That the offset is right beyond one reading, or stays right after a restart. Anything about balancing.
