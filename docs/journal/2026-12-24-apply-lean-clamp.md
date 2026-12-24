# Clamp the velocity loop's target lean to ±5 degrees (proposal 0017, accepted)

- **Date / commit:** 2026-12-24, built on `bf4f696` (this entry is added by the commit that makes the change)
- **Branch:** `ai-forward`
- **Environment:** laptop and the Docker dev container (`pid_controller` 4.43.1, `control_toolbox` 4.11.1). Nothing ran
  on the Pi or the robot.

## Goal and success criteria

The owner accepted [proposal 0017](../proposals/0017-clamp-the-target-lean.md), then asked for the guard to ask about gain
and limit edits instead of refusing them.

1. Both controller YAML files clamp the velocity loop's output and integral share to ±5 deg; `p`, `i`, `d` unchanged.
2. Every simulation scenario still passes with unchanged limits.
3. The guard change is ready for the owner to apply, with tests that can fail.

## Self-check (the 100 Hz path)

- **Cycle stage:** `update()` of `velocity_pid_controller`. Cost: one more `std::clamp` per wheel (read from source).
- **The concept:** the outer loop answers wheel speed with a target lean. If the body cannot follow (held by hand, or
  falling), the speed error stays and the integral keeps adding to the target. A target far beyond the real lean means
  the real lean no longer matters, so the wheels cannot reverse. A bound of 5 deg means any lean past 5 deg decides.
- **Measurement or admission:** no robot recording exists. The cause is reasoned, and reproduced in an offline model.
- **Gated:** yes. The guard refused the agent's edit; the owner changed the guard's gain rule to "ask" by hand, and the
  agent then made the edit the owner had accepted.

## What changed

- `rocko_controllers.yaml`, `rocko_sim_controllers.yaml`: the clamps, and comments saying why.
- `sim/cascade_linearisation.py --floor-test`: compares the old limits with the YAML (it compared the YAML with the
  proposal, which are now the same).
- `verify_sim.sh`: a comment, the as-built fall time with the clamp. No limit changed.
- [Proposal 0018](../proposals/0018-gain-edits-ask.md) and its patch: the guard change, for the owner to apply.
- [Proposal 0019](../proposals/0019-clear-the-integral-on-enable.md): clear the integral at every enable (found in review).
- Docs that described the ±150 deg limit as current.

## Verification

| Tier | Command | Result |
| --- | --- | --- |
| all, from clean | `tools/run_ladder.sh --clean`, both YAML files clamped | every step PASS **except the hook tests** (below) |
| 0 hook tests | in the same run | **FAIL**, 25 cases, all `wanted deny, got ask`: the owner's hand edit to the guard, which is not in this commit. The committed guard and its tests agree |
| 2 mock | `ros2 param get` on the running `velocity_pid_controller`, robot YAML | `u_clamp` and `i_clamp` ±5.0, `p` -2.0 loaded; `save_i_term` true (the default) |
| 3 sim | `verify_sim.sh scenarios` | U, I, V, K PASS; S2b, AB ok. U late \|pitch\| 0.043 deg. AB, expected to fall, fell at 6.88 s (about 4.1 s before the clamp) |
| offline model | `python3 -I sim/cascade_linearisation.py --floor-test` | before 0017 the wheels keep their direction after the lean is reversed (+5.18, then +5.19 m/s); as the YAML is they reverse (+5.18, then -5.19 m/s) |
| after the review fixes (comments only) | `verify_urdf.sh`; `verify_sim.sh scenarios AB`; `tools/run_ladder.sh --host` | PASS; PASS; PASS except the same hook tests |
| guard patch, in a scratch copy | the guard's tests; `mutation-check-guard.py` | 81 cases pass; 30 of 30 breakages caught |

The first full run, with only the simulation file clamped, failed the settings-match check, as it should: the check can
fail.

**Found on the way:** `mutation-check-guard.py` had not worked since 2026-11-24 (its copy left out `.git`, which the tests
read since then). The patch repairs it.

## Review rounds

| Round | Reviewer | Findings | Fixed / declined |
| --- | --- | --- | --- |
| 1 | realtime-auditor, ros2-control-reviewer | the clamp is correct; disabling keeps the velocity integral (`save_i_term` defaults to true), which also defeats H-10's documented workaround; stale `pid_controller` version | 0017's test restarts the service before each enable; H-10 and next-steps row 1.12 corrected; proposal 0019; versions updated |
| 1 | explainability-reviewer | the YAML comment did not say why 5; the guard's prompt spoke to the agent, not the person reading it; a ragged docstring | all fixed |
| 1 | docs-reviewer | old gain signs in `sim-plant.md`; 0017 called the old behavior "as the YAML is"; the as-built fall time in `verify_sim.sh` | all fixed |
| 2 | docs-reviewer (the fixes) | H-10 still named the old re-arm workaround; 0019's test lacked the build step and the signal to watch; 0017 did not say to select balance mode after a restart | all fixed |

**Afterwards, the same day:** the owner applied 0018's patch. The hook tests, red above, then passed (81 cases), and the
mutation check caught 30 of 30.

## Not verified — needs a human

That the clamp cures the one-way spin on the robot, and anything about balancing. The procedure, with what success looks
like and when to abort: [proposal 0017, the test](../proposals/0017-clamp-the-target-lean.md#the-test-for-a-human).

## Reproduce

`tools/run_ladder.sh --clean`, then `python3 -I sim/cascade_linearisation.py --floor-test`.
