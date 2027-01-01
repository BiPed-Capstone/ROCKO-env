# Make turning stop running away: both velocity loops read the average wheel speed (H-14)

- **Date / commit:** 2027-01-01, built on `5c5201b` (the commit that adds this file)
- **Branch:** `mujoco-sim`, local; not pushed
- **Environment:** WSL 2, Ubuntu 24.04, ROS 2 Jazzy, `pid_controller` 4.43.1, MuJoCo 3.12.0. Not the container

## Goal and success criteria

Asked for: both speed loops use the average wheel speed.

1. A turn command turns the 3D model at a bounded rate and stops when it ends. Limits written before the first run.
2. The same check fails with the old controller.
3. Every existing check still passes, on both physics. No gain or limit changes.

## What changed

- `AverageSpeedPidController` (new, one small class in its own library): extends the stock `pid_controller`. Named in both controller YAML files.
- `verify_sim.sh scenarios`: scenario `T`, only with `SIM_PHYSICS=mujoco`; `samples.csv` gained a yaw column
- `pid_controller` is now a build dependency as well as a run one

Why it works, what it does not do and the robot test: [H-14](../claude-analysis/balance-loop-findings.md).

**Rejected:** averaging in the hardware plugin (on the robot each motor is its own plugin, so none sees both wheels);
`pid_controller`'s measured-state topic (the balance loop would then wait on a Python node); a separate averaging controller in
the chain (every launch file, the supervisor and the checks would have to name it).

## Verification

| Tier | Command | Result |
| --- | --- | --- |
| 1 | `./build_ros.sh` with `ROCKO_SKIP_WIRINGPI=ON` | exit 0 |
| 0, 2 | `./verify_urdf.sh`, `./verify_mock.sh`, `./verify_supervisor.sh` | exit 0 each |
| 3 | `./verify_sim.sh` and `... scenarios`, planar | exit 0, exit 0 |
| 3 | the same with `SIM_PHYSICS=mujoco` (includes `T`) | exit 0, exit 0. `T` passed in all 7 runs: 120 to 122 deg, 44.5 deg/s, stopped |
| 3 | `T` with the stock `pid_controller` put back | **FAIL**, as it must: 1023 deg/s |
| 3 | `./verify_tools.sh`, `./verify_mock.sh tank` | exit 0 each, run before the review fixes below and not repeated |
| host | `tools/run_ladder.sh --host` | PASS |
| 4 | the robot | not run |

By hand, 3D: disabling and enabling the cascade twice in each of four launches brought all five controllers back each time. On
`world:=bumps` at 0.25 m/s the robot crossed both bumps and drove onto the ramp without spinning, with the default body
and with a 4.5 kg, 275 mm one (one run each; before the fix such runs ended in a spin or a fall).

## Found by the review

- **The load order mattered.** With the new class inside `librocko_env.so`, loading `pitch_pid_controller` first failed
  (`CreateClassException`). Our launch files load it third, so nothing had shown it. The class now has its own library, and
  both orders work.
- `T` would have passed if yaw were missing (NaN is never above a limit). It now says "could not judge".
- A comment claimed that a broken encoder could not look like standing still. It can: one that stops counting reads 0.

## Not checked

The robot; the Pi build (the class needs `pid_controller`'s headers, which its apt package includes); the dev container.
