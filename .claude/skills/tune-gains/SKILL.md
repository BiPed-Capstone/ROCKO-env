---
name: tune-gains
description: Guided, reproducible PID tuning for ROCKO's cascaded balance controller. Use when asked to tune, adjust, or reason about PID gains (p/i/d, i_clamp) in rocko_controllers.yaml, when the robot oscillates, falls, drifts, or feels sluggish, or when asked which loop to tune first.
---

# Tuning ROCKO's gains

## Two kinds of gain, and who owns each

| Kind | Where | Who changes it |
| --- | --- | --- |
| **Hardware gains** | `rocko_env/rocko_env/bringup/config/rocko_controllers.yaml` | A human. You write a proposal; once they accept the exact values you may make the edit, and the hook **asks** them to confirm it. |
| **Sim gains** | `rocko_sim_controllers.yaml`, next to it (the simulator's only gain file) | You, freely. The hook does not guard files with `sim` in the name. |

A hardware gain is the outcome of a physical experiment on one robot, one surface, one battery
voltage. You have no robot and cannot observe the result, so you never choose one. A sim gain is a
number tuned against a model; it is a *candidate* for the hardware file, never a replacement.

## What you can do without a physics simulation

Check the [verification ladder](../../../docs/architecture/verification-ladder.md) for how much of
Tier 3 (a physics simulation) is built, with limits. A simulator exists, but it is a model with estimated,
unmeasured parameters ([`sim-plant.md`](../../../docs/architecture/sim-plant.md)). Its balance
scenarios (`verify_sim.sh scenarios`, thresholds committed 2026-11-03 before any tuning) fail with
the hardware gains and pass with the sim gains (tuned in stage 5c-1, the velocity loop re-signed and retuned 2026-11-24 for the signs measured on the robot, proposal 0006), so any gain found against it is a candidate and never a result. The mock
hardware, which always exists, echoes commands and holds pitch at 0.0, so a balance controller always
looks fine against it and tuning against it teaches nothing. Do not invent a number or a pass
threshold (the scenario thresholds are in `verify_sim.sh`, and change only with a written reason).
Sim gains are tuned against those scenarios (*Tuning in simulation*, below; the first tuning run is
`docs/journal/2026-11-03-stage5c1-sim-gain-tuning.md`). For the **hardware** gains, until a human has
tested a candidate from a candidate-gains proposal (*Promoting a gain to the robot*), the work is:

- explain the loop and predict the direction of a change,
- find which loop a symptom implicates (table below),
- design **one** experiment and write the human's test procedure,
- record the result the human reports, in the format of
  [`reproducing-results.md`](../../../docs/guides/reproducing-results.md),
- build the missing sim (the `bootstrap-sim` skill) — that is the real unlock.

## Check the plant before touching a gain

If the feedback path is broken, tuning is fitting gains to noise and the work is thrown away when
the path is fixed. Before proposing gains, check the code and the findings doc for:

- Is the loop actually running at 100 Hz, without overruns?
- Does a failed sensor read still report "upright"? (finding C-2)
- Is the motor command still open loop — PWM straight from commanded velocity? (finding H-1)
- Is the D term differentiating a fused angle instead of reading gyro rate? (finding H-6: since 2026-11-24
  `rocko_controllers.yaml` takes it from the gyro, `["pitch", "pitch_rate"]`, with the axis and sign measured on
  the robot; proposal 0016's stand test is still pending)
- What the current state of each of these is: the HANDOFF box at the top of
  [`docs/next-steps.md`](../../../docs/next-steps.md). It is the one place that tracks them.

If any answer is yes, say clearly that tuning is premature and point at
[`balance-loop-findings.md`](../../../docs/claude-analysis/balance-loop-findings.md). Fixing the
plant is code you may write.

## The cascade, and which loop to tune first

```
velocity_pid_controller   (outer)  measured wheel velocity  -> commands TARGET PITCH
pitch_pid_controller      (inner)  measured pitch           -> commands WHEEL VELOCITY
left/right_add_feedforward_controller       adds feedforward -> motor PWM
```

**Always tune inner before outer.** The outer loop's plant *is* the closed inner loop; retuning
pitch invalidates every velocity gain you found. Concretely:

1. **Pitch loop alone.** Zero or disable the velocity loop and get the robot to hold an upright
   reference without oscillating.
2. **Velocity loop.** Only once pitch is stable and repeatable.
3. **Feedforward.** Last — it is a correction on top of a working cascade, not a substitute for one.

Read the current hardware values from
[`rocko_controllers.yaml`](../../../rocko_env/rocko_env/bringup/config/rocko_controllers.yaml); they are not copied here.

Integral on the outer loop of a cascade winds up whenever the inner loop cannot deliver the commanded lean. The
velocity loop's target lean and its integral share are clamped for that reason
([proposal 0017](../../../docs/proposals/0017-clamp-the-target-lean.md)): if a recording shows the target sitting at the
clamp, the clamp, not a gain, is deciding the response.

## Symptom → first suspicion

Offer these as hypotheses to test, never as edits to make.

| Symptom | Usually |
| --- | --- |
| Fast buzzing / chatter around upright | Pitch `p` or `d` too high; or D amplifying sensor noise (see H-6) |
| Slow rocking, growing | Pitch `p` too low, or loop delay eating phase margin |
| Holds still, falls when driven | Velocity loop commanding a lean the pitch loop can't reach |
| Drifts steadily off level | Missing integral term, or an uncalibrated IMU zero |
| Lurches after being held still | Integral wind-up against the clamp |
| Works on carpet, not tile, or worse as battery drains | Plant gain varies — that's H-1, open-loop motor command, not a gain problem |

## Tuning in simulation (once Tier 3 exists)

Written down now so it is followed when the sim lands.

1. **Define the score before you tune.** Write the metric and the pass threshold in the run journal
   first (settling time, peak pitch, steady-state velocity error, saturation count). A metric chosen
   after seeing the result is a story, not a measurement.
2. **One gain, one loop, one change at a time**, inner loop first. Gains found by moving three
   numbers at once do not transfer and teach nothing.
3. **Scenarios in two sets.** *Tuning scenarios*: hold upright 10 s; recover from a pitch impulse;
   follow a velocity step. *Held-out scenarios* you never tune on: different initial pitch, ±20 %
   on mass and wheel friction, an added sensor delay of one control period. A gain set that passes
   tuning scenarios and fails held-out ones is overfit to the sim's quirks. That is the main way a
   sim-tuned gain misleads, and it is the first thing a reviewer checks.
4. **Report the margin, not the pass.** "Passes with 4× headroom before saturating" is evidence;
   "passes" is not.
5. **State the sim-to-real gap** next to every number: what the sim does not model (backlash,
   software-PWM aliasing, battery sag, IMU latency). See ADR 0003.

## Promoting a gain to the robot

Never by editing the hardware YAML. Write a proposal
([`docs/proposals/`](../../../docs/proposals/README.md)) containing: the gain set, old → new, the
sim evidence including the held-out results, the gap statement, and the **hardware test**:

1. Tether or hold the robot; kill path ready.
2. Change one gain, in one loop.
3. What success looks like, and when to abort.
4. Record: commit SHA, launch file and config, battery voltage, surface, log location.

A human runs it. When they land on a set worth keeping, it goes into the YAML **with a comment giving
the date and conditions** — the file already carries commented-out historical values, and that
habit is a real record of the search.

## Safety before any on-robot test

Confirm what the tipover cutoff and the comms-loss failsafe are doing. Both now exist in code (findings
H-4 and C-3: `tipover_pitch_deg`, 35 deg proposed, with its re-arm band `rearm_max_pitch_deg`, 10 deg proposed, and `command_timeout_s`, 0.2 s proposed), but neither
has been run on a robot, and the cutoff does not stop the upstream PID integrators winding up, so a
re-arm can lurch (finding H-10). Put the status, and that, in the proposal's Risk section in so many
words. Their thresholds are a hardware decision (a named parameter, the value in a proposal).
