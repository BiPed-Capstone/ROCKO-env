# Proposal 0019 — Clear the velocity loop's integral at every enable

- **Status:** Open
- **Gate:** hardware gains and limits (the key sits on the gated gain lines of `rocko_controllers.yaml`)
- **Raised:** 2026-12-24, built on `bf4f696`, run journal:
  [2026-12-24 apply the lean clamp](../journal/2026-12-24-apply-lean-clamp.md)

## The change

In `rocko_controllers.yaml` and `rocko_sim_controllers.yaml`, `velocity_pid_controller`, add `save_i_term: false` to both
`gains` entries (after `u_clamp_min: -5.0`). Nothing else changes.

## Why

The integral term is the velocity loop's memory of past speed error. `pid_controller` declares `save_i_term` with
default `true`, and neither file sets it. With `true`, the reset that runs when the controller is activated keeps the
integral. So disabling balance mode and enabling it again starts with the last run's wind-up: up to 5 deg of target
lean with [proposal 0017](0017-clamp-the-target-lean.md)'s clamp (it was up to 150 deg). At pitch `p = 10` that is
about 50 rad/s of wheel command from a robot held at pitch 0. An enable should start from zero.

It may also have played a part in the 2026-11-25 floor test, if balance was enabled more than once without a restart;
nothing was recorded, so this cannot be checked.

It does not fix finding H-10 by itself: after a tipover trip the controllers stay active, so nothing resets them.

## Evidence

Read, not run: the default in the installed `pid_controller_parameters.hpp:98` (`pid_controller` 4.43.1), and
`PidController::on_activate` calling `reset()`, which keeps the integral when the parameter is true
(`control_toolbox` 4.11.1, `pid_ros.cpp`, `pid.cpp`). Two reviewers found it separately. The simulation's velocity loop
has `i = 0`, so no scenario shows it.

## Risk

Small: the integral then has to rebuild a steady lean after each enable. Until this is decided, restart
`rocko.service` before each enable.

## Test for a human

Stand, wheels off the ground, recorded, after 0017's stand test. Pull, build and restart the service as in
[0017's test](0017-clamp-the-target-lean.md#the-test-for-a-human), step 1, then select balance mode (LT+RT+RB). Enable, let the wheels run a few seconds, disable, hold
the robot still at pitch 0 (the balance point), enable again. Success: the target pitch (on the dashboard; the
reference in `/pitch_pid_controller/controller_state`) starts near 0 on the second enable. Abort (LB+RB or
cut power) if a wheel runs away.

## Decision

(Human fills in: date, accepted or declined, why.)
