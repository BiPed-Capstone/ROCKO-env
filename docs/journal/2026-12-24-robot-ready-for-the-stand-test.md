# Bring the robot up to date and ready for proposal 0017's stand test

- **Date / commit:** 2026-12-24; the robot runs `1dd1919` (this entry is added by a later, docs-only commit)
- **Branch:** `ai-forward`
- **Environment:** the robot's Pi, over `ssh rocko`, with the owner's permission for this session and the owner at the
  robot; robot on the stand, **disabled throughout**. The agent never enables the motors: the owner presses LB + RB

## Goal and success criteria

Everything in [proposal 0017's test](../proposals/0017-clamp-the-target-lean.md#the-test-for-a-human) that does not need
a person:

1. The Pi runs the pushed `ai-forward`, built from clean.
2. The service comes up in tank mode, disabled; balance mode then loads the IMU and all five controllers.
3. The running `velocity_pid_controller` holds the ±5 deg clamp.
4. The 100 Hz loop misses no cycle.

## What was done, and what it showed

No code changed. Every line is Tier 4 (the robot), disabled.

| Step | Result |
| --- | --- |
| git | laptop and Pi both clean, no stash; the Pi was 29 commits behind, fast-forwarded from `154c1f2` to `1dd1919` |
| `rm -rf build install log`, `./build_ros.sh` | exit 0, both packages, motor plugin included; the only warning is the unused `ROCKO_SKIP_WIRINGPI` in `rocko_interfaces` |
| start `rocko.service` | tank, disabled, phase ready, after about 8 s; every node alive. No `[BNO055]` line here: tank mode does not load the IMU |
| `POST /api/mode` `{"mode":"balance"}` | balance, disabled, phase ready, after about 9 s; every node alive |
| IMU | `BNO055 ready: pitch -5.75 deg, roll -0.94 deg, pitch rate +0.25 deg/s`, pitch offset -2.50 deg |
| controllers | `joint_state_broadcaster` active; the four cascade controllers loaded and inactive, as they should be while disabled |
| `ros2 param get /velocity_pid_controller ...`, both wheels | `u_clamp` ±5.0, `i_clamp` ±5.0, `p` -2.0, `i` -5.0, `d` -0.2, `save_i_term` true ([proposal 0019](../proposals/0019-clear-the-integral-on-enable.md) is not applied) |

**The -5.75 deg pitch is only how the robot was resting on the stand.** Nobody held it level or at its balance point.

Loop timing, `pi/rocko_run.sh python3 tools/loop_timing.py --seconds 60 --label balance-disabled-20261224`, balance mode,
disabled, dashboard and Foxglove servers running, not recording; 5983 of about 6000 samples received:

| Quantity | Median | p99 | Max |
| --- | --- | --- | --- |
| whole cycle [ms] (budget 10) | 2.40 | 3.49 | 3.66 |
| IMU read period [ms] | 10.000 | 10.028 | 10.054 |
| motor write period [ms] | 10.001 | 11.82 | 11.92 |

Battery voltage not recorded; robot on the stand, no floor. No missed cycle among the samples received: a missed one would show as a period near 20 ms. This matches the
[2026-11-24 baseline](2026-11-24-loop-timing-on-the-pi.md). The cascade was inactive, so its own `update()` time is still
unmeasured.

Messages in the log that do not matter for the test:

- The three optional extras are not working: battery monitor (`/dev/i2c-3` missing), buzzer (no PWM output), status
  screen (no `PIL`). [Fit the extras](../guides/fit-the-extras.md) has the setup. **Battery voltage has to come from a
  meter** until then.
- The mode switch prints `pal_statistics ... context cannot be slept with` as the old stack shuts down.
- `legacy` anti-windup is reported as deprecated; it still acts in `control_toolbox` 4.11.1, which
  the Pi has and whose source proposal 0017 cites.

## Not verified — needs a human

Whether the clamp cures the one-way spin, and anything about balancing. Next, with the owner: pitch held level, pitch at
the balance point (stop if near 10 deg either way), then 0017's stand test, recorded.

## Reproduce

On the Pi, in `~/ROCKO-env`, robot on the stand:

```bash
sudo systemctl stop rocko.service
git pull --ff-only
rm -rf build install log
./build_ros.sh
sudo systemctl start rocko.service
curl -s -X POST -H 'Content-Type: application/json' -d '{"mode":"balance"}' http://localhost:8080/api/mode
curl -s http://localhost:8080/api/state
pi/rocko_run.sh ros2 param get /velocity_pid_controller gains.pitch_pid_controller/left_wheel_joint.u_clamp_max
pi/rocko_run.sh python3 tools/loop_timing.py --seconds 60 --label balance-disabled-20261224
```
 The raw outputs are in the Pi's home folder and are not in the
repo: `build_20261224.log`, `start_20261224.log`, `balance_20261224.log`, `loop_timing_20261224.txt`.
