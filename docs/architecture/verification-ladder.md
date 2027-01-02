# The verification ladder

When an AI changes this repo, something has to check the change. This page says what can be checked
today, what each check proves, and — more important — what it cannot. **It is the single place that
records the status of each tier.** Every other page links here instead of restating it.

> Last verified 2026-10-27 on the `ai-forward` branch, in the `rocko-env-dev` container
> (`ros:jazzy`, **arm64** on Docker Desktop for macOS; `pid_controller` 4.42.1). An x86_64 container
> has not been tried. Evidence is in the
> [run journal](../journal/2026-10-27-ai-forward-bootstrap.md). On 2026-10-29, after the container
> was recreated for the [mount check](../journal/2026-10-29-container-mount-check.md), these all
> passed again: the hook tests, a clean `build_ros.sh`, `verify_urdf.sh`, and `verify_mock.sh` in both
> modes. The `pid_controller` version was not read again. On 2026-10-31, on code built on `3882790` plus
> the stage 2 commit, `build_ros.sh`, `verify_urdf.sh`, `verify_mock.sh` and
> `verify_mock.sh tank` passed again (the hook tests were not rerun: no hook file changed), and the new
> [compile-only check](#the-compile-only-check-for-the-motor-plugin-not-a-tier) passed. All of these
> were run again after the fixes from that stage's first review round, and passed, together with the
> new [host unit test](#the-host-unit-test-of-the-imu-fault-tracker-not-a-tier). After the fixes from
> review round 2 (including a new `write()` in `Motor12VoltQuadEncoder.cpp`), `build_ros.sh` (exit 0,
> no compiler warnings), `verify_urdf.sh`, `verify_mock.sh`, `verify_mock.sh tank` and the compile-only
> check (on the edited file) passed, and the host unit test was run by hand and passed. Evidence:
> [stage 2 journal](../journal/2026-10-31-sim-plant-and-critical-fixes.md). Later on 2026-10-31, with
> the stage 3 code (the `SimPlant` plant) (committed as the stage 3 commit), `build_ros.sh`
> (exit 0, no compiler warnings), `verify_urdf.sh` (7 expansions, after the stage 3 review round 2 fixes; the host plant unit test then had 70 checks), `verify_mock.sh`,
> `verify_mock.sh tank`, the compile-only check, the hook tests (81 cases) and the new
> `verify_sim.sh` (exit 0) all passed. Evidence:
> [stage 3 journal](../journal/2026-10-31-sim-plant-and-critical-fixes.md#stage-3--the-plant-simplant-tier-3-partly-built).
> On 2026-11-02, on the stage 4 code (the tipover cutoff, the teleop watchdog, the pitch rate and the
> checks for them; uncommitted when this paragraph was written, on top of `85bdc31`), the integrator
> ran `build_ros.sh` (exit 0, 0 compiler warnings), `verify_urdf.sh` (PASS, now 14 interfaces in
> balancing mode and one allowed wiring difference), `verify_mock.sh` in both modes (PASS), the
> compile-only check (PASS), the hook tests (81 cases), the host tests (listed
> [below](#the-host-tests-of-the-stage-4-safeguards-not-tiers)) and `verify_sim.sh`, which now makes
> 8 launches: PASS. They were all re-run after the code fixes made following the first docs pass
> (a clean build with 0 warnings; every host test passing). On 2026-11-03 (stage 4 review round 4, authorised by
> the person; the code is done and its review is still to run) the feedforward age limit (finding H-11) added check
> `FF` and a host test: `verify_sim.sh` now makes 9 launches and passed all 7 checks (`S1 S2a H4 C3 C2 H6 FF`)
> in 157 s. Evidence:
> [stage 4 journal](../journal/2026-10-31-sim-plant-and-critical-fixes.md#stage-4--safeguards-against-the-sim-h-4-c-3-c-2-downstream-h-6).

## Why a ladder

An agent that writes code and checks it is a feedback loop, and its checks are the sensor. A sensor
that can't report a problem is dangerous in exactly the way finding **C-2** describes: an IMU that
returns pitch = 0.0 when it fails tells the controller the robot is upright at the moment it is
blind. A check that always passes does the same to the agent.

So each tier below has to be able to **fail**, and the tiers are ordered by how much they can see.
A change is only as verified as the highest tier that actually ran.

## The tiers

The exact commands, expected output and failure modes are in the
[`build-verify` skill](../../.claude/skills/build-verify/SKILL.md); a walk-through for a person is
[Verify a change without the robot](../guides/verify-in-container.md).

| Tier | Name | Script | Status |
| --- | --- | --- | --- |
| 0 | Static | `verify_urdf.sh` (container); `.claude/hooks/test-guard-protected-files.sh`, `.githooks/test-git-hooks.sh` (laptop) | **Works.** Needs a Tier 1 build first (`verify_urdf.sh`), which now checks seven expansions, that every hardware plugin they name is declared in the plugin XML and exported by a C++ source that CMake builds, with the XML's library and export matching `CMakeLists.txt` (`tools/check_plugin_names.py`, which reads text: off the Pi the real plugins are never loaded), and the sim config's drift. The git hooks it tests are not installed in this clone until [proposal 0002](../proposals/0002-unattended-run-settings.md) item E |
| 1 | Build | `build_ros.sh` (container) | **Works** off-Pi, *without* the motor plugin (which only the [compile-only check](#the-compile-only-check-for-the-motor-plugin-not-a-tier) looks at); exits 1 when the build fails. **The Pi build (flag `OFF`) was run by the owner** on 2026-11-19 (tank mode then ran with the motor plugin; reported, not recorded: [journal](../journal/2026-11-19-first-robot-run-tank-mode.md)) |
| 2 | Mock | `verify_mock.sh`, `verify_mock.sh tank`, `verify_supervisor.sh` (container) | **Works**; shown to fail on deliberate breaks. Since 2026-11-22 the tank run also requires `TankTeleop.py` to have started and `game_controller_node` not to have died, with no controller attached. `verify_supervisor.sh` (2026-11-23) checks the robot supervisor's rules against the mock: [below](#the-supervisor-check-verify_supervisorsh-tier-2) |
| 3 | Simulation | `verify_sim.sh` (container; needs a Tier 1 build first). The plant is `rocko_env/SimPlant`, described in [sim-plant.md](sim-plant.md) | **Since 2026-11-24 the sim runs the robot's MEASURED signs (`encoder_sign` +1, negative velocity gains: proposal 0006 option A) with the true wheel speed (U-2), the outer loop's `p` is retuned for it, and the scenario results are in the [retune journal](../journal/2026-11-24-sim-measured-signs-retune.md); sentences below that give older pass/fail numbers describe the earlier halved-speed model with the assumed sign.** **Tier 3 is built: a model with ESTIMATED, unmeasured parameters (row 2.2, [proposal 0007](../proposals/0007-measure-robot-parameters.md), not done), the encoder and pitch signs MEASURED on the robot 2026-11-23/24 ([proposal 0006](../proposals/0006-velocity-loop-sign-check.md); the owner applied option A to the real `rocko_controllers.yaml` on 2026-11-24), scenarios U, I and V pass with sim-tuned gains that differ from the hardware gains (a candidate only: [proposal 0008](../proposals/0008-candidate-gains-and-tethered-test.md)), S2b fails as it must; in the ±30 % sweep with today's gains (2026-11-25, [results](../../sim/results/2026-11-25-measured-signs-sweep.md)) 24 of 25 cases pass and nothing falls, and one V run of one corner (`m-h-k-d+`) rose too slowly once (3.107 s against 3.0 s; 7 of 8 runs pass; cause not found); it says nothing about whether the robot balances.** Marked built on 2026-11-07 by the orchestrator's decision, after the review loop. What exists: two of the checks that define "built" exist and pass: S1 (the real cascade runs against the simulated robot and pitch responds to the wheels) and S2a (with no motor torque the simulated robot falls). Four checks of the stage 4 safeguards also exist and pass: H4 (the tipover cutoff), C3 (the teleop watchdog), C2 (an IMU outage, and what `controller_manager` does after the resulting `ERROR`) and H6 (the pitch PID's D term reads the gyro rate). The upright, impulse and velocity-step scenarios and S2b (the upright scenario with the pitch loop's sign flipped must fail) **exist since stage 5 (2026-11-03)**, in a separate mode, `verify_sim.sh scenarios`, with thresholds committed before any tuning. With the hardware gains the three scenarios fail (first run 2026-11-03: U oscillates at about 2.4 Hz up to 30 deg, I and V fall; [stage 5 journal](../journal/2026-11-03-stage5-balance-in-sim.md)). **Since stage 5c-1 (2026-11-03) U, I and V pass with tuned sim gains** in `rocko_sim_controllers.yaml` (pitch p 15, d 1.0; velocity p 25, i 0), thresholds unchanged, S2b and AB still `ok`; V only just (old V metric: overshoot 23.5 to 29.1 % in 6 runs against a 30 % limit, nominal 15 to 24 % under the corrected metric; the previous gain set failed 1 run in 4), and AB fell at 3.8 s against its 3.0 s floor then (4.11 s with today's gains, retune journal) ([stage 5c-1 journal](../journal/2026-11-03-stage5c1-sim-gain-tuning.md)). **The ±30 % sweep (stage 5c-2, `sim/parameter_sweep.py`)** on body mass, centre-of-mass height, motor gain and IMU delay (25 cases: nominal, one at a time, 16 corners; U and I once, V three times) found no fall: U and I pass in all 25 cases, with the old metric V's overshoot failed in all 3 runs of one corner (heavy, tall, weak motor, 26 ms; 49-51 %, the linear model predicts 44.8 %) and in single runs of 6 other cases, including the nominal one, which look like the verifier's noise ([stage 5c-2 journal](../journal/2026-11-03-stage5c2-sweep.md)). That noise was found and V's overshoot metric changed on 2026-11-07, limit unchanged: nominal V 20 of 20 pass, the corner still fails 3 of 3 ([journal](../journal/2026-11-07-c3-v-verifier-noise.md)). **The sweep re-run with the new metric** (2026-11-07, same 25 cases, `03238ca`; [journal](../journal/2026-11-07-stage5c2-sweep-rerun.md)): PASS 18, MARGINAL 4, FAIL 2, COULD NOT JUDGE 1; still no fall, U and I pass in all 25; V fails in all 3 runs of the same corner (45-47 %), in one run of `m+` (68 %, the gamepad watchdog fired mid-step: a harness delivery stall) and could not be judged in 2 runs of `d+` (a plant sample stamp went backwards; cause found 2026-11-07: the container's system clock, which stamps `controller_manager`'s messages, stepped back about 16 ms while the cycles and the physics run on the steady clock; the refusal is correct; 9 re-runs of `d+` V all judged, 8 pass and 1 fails at 31.5 % after a 46 ms late cycle made the model really surge; [review fixes](../journal/2026-11-07-stage5c-review-fixes.md#3-why-v-could-not-judge-two-d-runs-the-containers-system-clock-stepped-back)). Tier 3 is called built with the limits stated at the start of this row: every physical parameter is an estimate (the encoder and pitch signs were measured on the robot, proposal 0006), and the `tune-gains` held-out set (another start, ±20 % mass and friction, one more control period of delay) has not been run in the nonlinear sim (a 30 ms IMU delay was checked on the linear screen only). A fifth scenario, AB, keeps finding H-12 (the outer loop's sign problem under the as-built signs) visible as an expected fall. The plant's parameters are estimates, not measurements, so every result is about the model and says nothing about the robot. [ADR 0003](../decisions/0003-simulation-target.md) is still `Proposed` (it names Gazebo; `SimPlant` was built first) |
| 4 | Robot | A person, tethered | **Human only.** Not something an agent can run or observe. **Reached in tank mode** since 2026-11-19 (owner's reports; battery, surface and commit not always recorded): it drives, from a USB controller on the Pi since 2026-11-22, the motors hum ([journal](../journal/2026-11-19-first-robot-run-tank-mode.md)). **Stand checks for balancing** on 2026-11-23/24: gyro axis and sign, encoder signs, loop timing ([journals](../journal/README.md)). **Balance mode was enabled on the floor on 2026-11-25: it did not balance** ([journal](../journal/2026-11-25-level-pitch-offset-and-lean-clamp.md)). The robot has never balanced |

Before any tier that uses the container, `check_container_mount.sh` (run on the laptop) says whether
the container is looking at your checkout. It is a precondition, not a tier: it proves one thing and
leaves out others (see the blind spots).

### The compile-only check for the motor plugin (not a tier)

`check_motor_plugin_compiles.sh` (repo root, runs in the container, after a Tier 1 build because it
needs the `rocko_interfaces` headers) runs `g++ -std=c++17 -fsyntax-only -Wall -Wextra` on
`Motor12VoltQuadEncoder.cpp` against stub `wiringPi.h` and `softPwm.h` in `tools/compile_check/stubs/`.
Run it from the repo root on the laptop:

```bash
docker compose -f docker/compose.yml exec -T ros2 /ros2_ws/src/ROCKO-env/check_motor_plugin_compiles.sh
```

Exit 0 passes, 1 is a compile error (it prints `FAIL (compile-only)`), 2 means it could not run. An
optional first argument names another `.cpp` to check. It is **not a tier**: it sits beside Tier 1,
checks one file Tier 1 leaves out, and never links, never runs and writes no object file. The stubs
hold declarations only and `#error` unless `-DROCKO_COMPILE_CHECK_ONLY` is passed. See what it proves
in the next table.

### The host unit test of the IMU fault tracker (not a tier)

`tools/imu_fault_tracker_test.cpp` tests `ImuFaultTracker.hpp`, the header-only counter that decides
when the IMU plugin returns `ERROR` (finding **C-2**, next-steps row 0.1). It needs only a C++17
compiler and the one header, no ROS, so it runs on the laptop or in the container. From the repo root:

```bash
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/hardware/sensors/bno055/include \
    tools/imu_fault_tracker_test.cpp -o /tmp/imu_fault_tracker_test && /tmp/imu_fault_tracker_test
```

Success is the line `all ImuFaultTracker tests passed` and exit status 0; a failed check aborts with
a non-zero status. It is **not a tier**: it checks the counting rules of one class (the consecutive
limit, the 10-of-20 window, a good read clearing the run, the total never resetting) and nothing
about `BNO055.cpp`, the sensor, timing or a robot. It is not run by any script here, so nothing
makes anyone run it.

### The host unit test of the BNO055 UART framing (not a tier)

`tools/bno055_uart_protocol_test.cpp` tests `Bno055UartProtocol.hpp`, a header-only helper for the
BNO055's UART register protocol (finding **C-1**, next-steps row 1.1). **No plugin includes the
header yet**: it is the part of the C-1 IMU migration that can be checked without a robot, and the
rest is [proposal 0010](../proposals/0010-c1-imu-uart-and-encoders-in-cpp.md). It needs only a C++17
compiler, no ROS. From the repo root:

```bash
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/hardware/sensors/bno055/include \
    tools/bno055_uart_protocol_test.cpp -o /tmp/bno055_uart_protocol_test && /tmp/bno055_uart_protocol_test
```

Success is the line `all Bno055UartProtocol tests passed (389 checks)` and exit status 0; each failed
check prints `FAIL <line>: <expression>` and the run exits 1. It is **not a tier** and no script runs
it. It checks that the header builds request frames, checks reply frames and decodes the 12-byte
gyro-plus-Euler burst as its own comments say. It cannot check that those comments match the BNO055
datasheet (each fact is marked UNVERIFIED in the header), and says nothing about timing, the serial
port, the sensor or the robot.

### The simulation check, `verify_sim.sh` (Tier 3, built with the limits in the table above)

`verify_sim.sh` (repo root, runs in the container, after a Tier 1 build) launches
`rocko_sim.launch.py` once per check and judges what it saw. Run it from the repo root on the laptop:

```bash
docker compose -f docker/compose.yml exec -T ros2 /ros2_ws/src/ROCKO-env/verify_sim.sh
```

With no arguments it runs every check: 7 checks in 9 launches, about 2.5 minutes in total (157 s on 2026-11-03; one
measurement in the arm64 container; not a promise). To run only some, name them (any of `S1 S2a H4 C3
C2 H6 FF`, in any order), for example `verify_sim.sh H4 C3`. An unknown name exits 2.

Exit 0 prints `PASS (simulation: S1 S2a H4 C3 C2 H6 FF)` (the names that ran), then a line for each; 1 is
a failure (it says which run and why); 2 means it could not run (no build, a `controller_manager`
already running, an unknown check name) or `COULD NOT JUDGE (simulation: ...)`: a probe saw no messages or no
movement, so read its reason and the kept run directory. On anything but a pass the run directory is
kept and its path printed. The runs, with the thresholds it holds (each is explained next to its
definition in the script):

| Check | Launch | What it does | Passes when |
| --- | --- | --- | --- |
| S1 baseline | `teleop:=false` | Upright start, no wheel command beyond the cascade's own | Pitch stays within 0.01 deg of its start |
| S1 command | the same | The same, plus a 5 rad/s feedforward on both wheels | Pitch moves at least 0.5 deg: it changes **because** the wheels moved |
| S2a | `disable_torque:=true`, `initial_pitch_deg:=2.0` | With no motor torque the robot must fall | `\|pitch\|` passes 35 deg within 0.48 s of starting to move. A run in which `SimPlant` logs that it cut a control period short (a container stall: it drops physics time, so a fall timed in wall-clock stamps looks slower) is COULD NOT JUDGE, exit 2, not a failure (2026-11-25: one 193 ms stall made a 0.43 s fall read 0.622 s; [journal](../journal/2026-11-25-offline-sim-work.md)) |
| H4 | `initial_pitch_deg:=40` | Finding H-4. Starts 5 deg past the tipover limit; reads the wheel commands from `controller_manager`'s introspection topic (`/controller_manager/introspection_data/full`, best-effort QoS); after the trip it publishes **one** re-arm message, `ros2 topic pub --once -w 2 /tipover_rearm std_msgs/msg/Empty {}`, while the robot is still past the limit (both wheel controllers subscribe to that topic; `-w 2` because plain `--once` re-arms only one wheel, as discovery of the second subscriber takes about 3 s). Since 2026-11-07 it records until it holds a sample stamped 1 s after the later refusal, however late the re-arm went out (it was refused 3.7 to 19 s after the first write in the kept runs; the fixed 16 s window this replaced made 2 of 4 runs fail), capped at `TIPOVER_RECORD_MAX_S` = 120 s; and a message that is not refused by both controllers within 5 s is treated as lost and sent again, up to `REARM_ATTEMPTS` = 3, each attempt judged alone ([journal](../journal/2026-11-07-h4-verifier-fix.md)) | Both `left_` and `right_add_feedforward_controller` log `TIPOVER CUTOFF TRIPPED` before the robot is released (so in the first cycle they write); every command written while `\|pitch\| > 35 deg` is exactly `0.0` on both wheels (at least 50 such samples, or it says `COULD NOT JUDGE`); **both** controllers log `Tipover re-arm refused` for the **same** message (each within 5 s of its publish returning and stamped after it started), no refusal is logged before the first re-arm was sent, and neither logs `RE-ARMED`; the commands are watched for at least 1 s after the later refusal; the controllers are still active at the end |
| C3 | `teleop:=true` | Finding C-3. The real `DiffDriveController.py` runs. A fake gamepad publishes `TwistStamped` (`linear.x` = 0.05 m/s) on `/diffbot_base_controller/cmd_vel` at 20 Hz for 2 s and then stops | `command_timed_out` goes `False` while it drives and `True` between 0.2 s and 0.3 s after the last command; the velocity reference is non-zero while driven and exactly `[0, 0]` after the timeout; both log lines appear, and `teleop commands resumed` comes **before** the first `teleop command timed out` (a time-out logged before any command had arrived would not show the watchdog firing); the controllers are still active and `/dynamic_joint_states` keeps arriving. Every time is a **send** time (the DDS source timestamp of each message, including the check's own commands, which it hears back), so a stall of the checking script does not move what it measures. If the script stalls and sends a command late, the watchdog must fire in that gap too: no `True` may come sooner than 0.2 s (less 10 ms) after the latest command, and in every silence longer than 0.3 s the node must be timed out by 0.3 s after it began. Since 2026-11-07 a command counts only once its `publish()` call has returned and `DiffDriveController` has run two 10 ms cycles since (seen from the reference it publishes every cycle), because in the container a `publish()` call and the node itself have each been seen to stall about 0.3 s ([journal](../journal/2026-11-07-c3-v-verifier-noise.md)) |
| C2 short | `initial_pitch_deg:=2.0`, IMU outage of 0.03 s (3 reads) starting 1 s after release | Finding C-2 downstream | No `ERROR`: `controller_manager` does not deactivate the hardware; the wiring is intact afterwards; no exported pitch sample is exactly `0.0` or NaN after the first finite one |
| C2 long | the same, outage of 0.2 s (20 reads) | | `SimPlant`'s `read()` returns `ERROR` and `controller_manager` logs `Deactivating following hardware components as their read cycle resulted in an error ... SimRocko`; no exported pitch sample is exactly `0.0` or NaN. The wiring is **not** required to stay up. The script prints what `controller_manager` did next, but does not judge it |
| H6 | `initial_pitch_deg:=2.0` | Finding H-6. Reads `/pitch_pid_controller/controller_state` and the plant's exported `pitch_rate` | `feedback_dot` is finite, reaches at least 1 deg/s, equals the exported `pitch_rate` of the same cycle (tolerance 1e-9 deg/s), and `error_dot` is `-feedback_dot` |
| FF | `teleop:=false` | Finding H-11 (the feedforward age limit). Two `ros2 topic pub` processes publish 5 rad/s on `/left_feedforward` and `/right_feedforward` at 100 Hz (the rate `DiffDriveController.py` uses) for 4 s, then are killed | A listener (`scenario_checks.py feedforward-sends`) records when every message was really sent (its DDS source timestamp). If a time-out was logged in the last `FF_LOG_GAP_S` (1 s), the publishers keep going (up to `FF_EXTEND_MAX_S`, 5 s more) until 1 s has passed without one, so the controller's one-line-per-second log limit cannot hide the line FF waits for. Each wheel's controller logs `Feedforward on ... ms old` exactly once after that wheel's **last message sent**, between 0.19 s and 0.5 s after it (`FF_AGE_S` less one 10 ms cycle, and `FF_AGE_S` + `FF_MARGIN_S`), never before the publisher started; the controllers stay active (only the feedforward term goes to 0.0). A time-out logged while the publisher was still running is printed as a note with the send gaps the listener saw, not a failure; if it came less than 1 s before the last message and no line follows, FF exits 2 (could not judge). `FF_AGE_S` (0.2) must equal `kMaxFeedforwardAgeNs`: `sim/check_sim_config.py` compares them in Tier 0 |

Each run also checks the wiring unless the check says otherwise: the four cascade controllers and
`joint_state_broadcaster` active, the `SimPlant` component active, all 14 interfaces present, both
wheel commands claimed. The robot is held still until the cascade first commands both wheels (see the
*release hold* blind spot below), so the clock of a run starts there. In S1 command and S2a the robot
falls past 35 deg, so the tipover cutoff trips; the run prints a note, and neither check depends on it,
because the fall is already under way when it trips.

#### The balance scenarios: `verify_sim.sh scenarios` (a separate mode)

The checks above ask whether the plumbing and the safeguards work. The scenarios ask whether the
controllers **hold the simulated robot up** (`bootstrap-sim` step 7). They are a separate mode, never
part of the default run, so a red scenario cannot hide a red plumbing check and a green default run
never claims balance:

```bash
docker compose -f docker/compose.yml exec -T ros2 /ros2_ws/src/ROCKO-env/verify_sim.sh scenarios
docker compose -f docker/compose.yml exec -T ros2 /ros2_ws/src/ROCKO-env/verify_sim.sh scenarios U S2b   # only some
```

Seven launches: **U** (hold upright 10 s from a 2 deg start), **I** (recover from a 100 deg/s push to the
lean rate), **V** (follow a 0.1 m/s velocity step sent through the real `DiffDriveController.py`), **K**
(since 2026-11-16, finding H-13: V with a 0.5 m/s step, the smallest non-zero command the gamepad path can
send, and 5 s to reach 90 %; red with the command ramp off, `K_MAX_LINEAR_ACCEL_M_S2=1000`; launched
with a 1 s watchdog timeout instead of the robot's 0.2 s, because K is about the ramp and a container
stall fired the watchdog mid-step in about 1 run in 3 (`STEP_WATCHDOG_S`, also used by V); if it fires anyway K exits 2, could not judge;
[journal](../journal/2026-11-16-teleop-dashboard-logging.md)), **S2b**
(U with the pitch loop's sign flipped, `pitch_sign:=1`: it must fail by the pitch diverging within 1 s)
and **AB** (U with the as-built, unflipped velocity gains and the measured encoder sign: a characterisation of finding H-12, expected to
fall by the slow run-away, no sooner than 3 s; its time to fall is printed; it runs `encoder_sign:=-1` against the sim's negative gains, which is that loop at a zero reference, see [sim-plant.md §2.4](sim-plant.md)). U, I, V, K and S2b run with
`encoder_sign:=1`, the sign **measured** on the robot (2026-11-24, proposal 0006). The thresholds, and why each is what it is, are in one place, the scenario block at the top of
`verify_sim.sh`; the [stage 5 journal](../journal/2026-11-03-stage5-balance-in-sim.md) has them as a
table, committed before any tuning. Each run writes `samples.csv` (pitch, pitch rate, mean measured
velocity, wheel travel and the right wheel's velocity against time since release) and `metrics.json`.

Each scenario prints `SCENARIO <name>: PASS`, `FAIL` or `COULD NOT JUDGE` (S2b and AB print `ok` when they
behave as expected). Exit 0 only if U, I, V and K pass and S2b and AB are `ok`; 1 if any is not; 2 if a run
could not be judged and none failed. Until the sim gains were tuned, a failing U, I or V printed
`FAIL (expected until the sim gains are tuned)` (the switch is `SCENARIOS_EXPECTED_RED` in the script, 0 since
stage 5c-1), and the exit status was 1 either way. With the hardware gains U, I and V fail (seen 2026-11-03,
exit 1; stage 5 journal); with the sim gains tuned in stage 5c-1 the mode exits 0 (U, I, V `PASS`, S2b and AB
`ok`; [stage 5c-1 journal](../journal/2026-11-03-stage5c1-sim-gain-tuning.md), with each scenario's distance from its thresholds).
**V's overshoot metric (changed 2026-11-07, limit unchanged):** the measured velocity comes from the
encoder replica, which then divided each cycle's travel by an assumed 10 ms (finding U-2, fixed 2026-11-23), so a control cycle
the container runs late (26-30 ms seen) reads as a 15-20 % jump that decays over 0.2 s. Judged on the
largest exported sample, that failed nominal V runs at random (32.6 and 37.9 % against 30 %). V now judges
the peak of the same velocity recomputed with each cycle's real length (from the plant samples' stamps);
the highest exported sample is still printed. With it: 20 of 20 nominal runs pass (15.9-24.5 %; exported
18.6-30.7 %) and the corner `m+h+k−d+` still fails 3 of 3 (46.5-46.8 %; 2026-11-07, the old gains and the assumed sign)
([journal](../journal/2026-11-07-c3-v-verifier-noise.md)).
**Two more changes to V on 2026-11-16, limit unchanged** ([journal](../journal/2026-11-16-teleop-dashboard-logging.md#a-red-v-and-its-two-causes)):
V is launched with the 1 s watchdog timeout K uses (`STEP_WATCHDOG_S`) and exits 2 if the watchdog fires
anyway, because since the command ramp a watchdog trip mid-step (a harness stall) is a step to zero and a
second ramp, which overshoots about 50 %; and the true-cycle-length velocity takes a stamp gap shorter than
10 ms as one nominal period, because such a gap is a late-stamped message, not a short cycle (it had read
70.7 % where the exported samples peaked at 17.2 %).
U starts at 2 deg on purpose: from exactly upright the model's equilibrium is exact, and U passes
trivially (seen, in a scratch copy; see the table of deliberate breaks below).

### The supervisor check, `verify_supervisor.sh` (Tier 2)

`verify_supervisor.sh` (repo root, runs in the container, after a Tier 1 build) starts `rocko_robot.launch.py
use_mock_hardware:=true` and runs `tools/supervisor_flow_check.py` against it, which drives the supervisor through its
two services and a simulated `/joy`: boot into tank, disabled, ready; enable and disable; a refused mode change while
enabled; tank to balance and back; both controller combos; what happens when a stack node is killed and when the
launch is stopped; and (section 12, since 2026-11-27) the optional extras: with none of their hardware in the container,
each must report ERROR while the robot still enables, a made-up flat battery on `/rocko/battery` must refuse an enable
and stop refusing once the readings stop, and a killed `Buzzer.py` must change nothing. [`tools/run_ladder.sh`](../../tools/run_ladder.sh) runs it. Run it from the repo root on the laptop:

```bash
docker compose -f docker/compose.yml exec -T ros2 /ros2_ws/src/ROCKO-env/verify_supervisor.sh
```

It is a wiring-and-rules check on the mock: it cannot show anything about the motor plugin, the real IMU, pitch (the mock
holds it at 0.0, so the balance-mode pitch rule is only exercised through the host test) or timing on the Pi. How many
checks it makes, how long it took, whether it was shown to fail on deliberate breaks, and what it printed: see
[journal 2026-11-23](../journal/2026-11-23-robot-supervisor.md) (the results are recorded there, not here). Two host tests
with no ROS back it: `tools/supervisor_state_machine_test.py` (every rule of the state machine) and
`tools/balance_teleop_test.py` (the balance teleop node with stand-ins), alongside the extended
`tools/tank_teleop_test.py`. Not a tier.

### The operator-tools check, `verify_tools.sh` (uses the Tier 3 simulation)

`verify_tools.sh` (repo root, runs in the container, after a Tier 1 build) checks the tools around the
robot against the simulated robot: recording and the web dashboard. Run it from the repo root on the laptop:

```bash
docker compose -f docker/compose.yml exec -T ros2 /ros2_ws/src/ROCKO-env/verify_tools.sh
```

It starts `rocko_sim.launch.py record:=true`, lets it run 8 s, stops it with SIGINT sent to the launch
process alone (Ctrl-C in a terminal signals every process at once, which hides a recorder the launch
fails to stop), requires that nothing the launch started is still running, and reads the run folder with
`sim/check_recording.py`. Then it starts the launch again with the dashboard and runs
`sim/check_dashboard.py` (below; since 2026-11-22 it also publishes a fake `/joy` and `/tank_teleop/enabled` and requires the dashboard to show them by name, a NaN axis as `null`, and the page to contain the controller drawing). Exit 0 prints `PASS (tools: record dashboard)` after an `ok` line per
part; 1 is a failure (one `FAIL` line per problem, the folder is kept);
2 means it could not run. It passes when exactly one run folder was made, its `run.yaml` holds the
label, `sim`, the launch file, the battery and surface that were passed, a commit, and a config hash
that matches the file, the bag was closed properly (`bag/metadata.yaml` exists, storage `mcap`), and every
topic in the script's `REQUIRED_TOPICS` has messages (`/dynamic_joint_states` at least 200).

Seen to fail (2026-11-16): on its first run, for a real fault (the recorder ignored the stop signal when
started from a background script, so the bag was never closed: `bag/metadata.yaml is missing`; fixed in
`RecordRun.py`); with `/left_feedforward` commented out of the recorder's list
(`FAIL  /left_feedforward has no messages in the bag`); and, once it signalled the launch alone, for a
second real fault a reviewer found: started through `ros2 run`, the recorder never received the launch's
stop and kept recording after it (`FAIL: processes outlived the launch`; fixed in `launch_recording.py`).

**The dashboard part** starts the sim leaning 2 deg, so there is a pitch transient to compare, and passes
when: the page loads and names no outside address; `/api/state` has fresh values and says `sim`; every
pitch point in the dashboard's history is within 0.5 deg of the pitch the checker itself heard on
`/dynamic_joint_states` at that moment, and the history shows the start-up lean (at least 1 deg, or two
flat lines at zero would prove nothing); the dashboard node publishes on no topic but ROS's own two and its recording
report on `/diagnostics`, and
has no service client but the supervisor's two and the buzzer's mute switch; a POST from another site's `Origin`, a second Record and a path that climbs out of
the log folder are refused; and Record then Stop over HTTP make one closed run, listed and downloadable,
that `check_recording.py` accepts. Since 2026-11-27 it also presses the status screen's record button as the screen
does (`/rocko/record`, with `record_button_s` set to 5 s at runtime) and requires: a "rocko/recording" report saying it
runs; the recording stopping **by itself**, not before 5 s and not later than the 25 s a bag may take to close after
that; the run closed and listing `run.yaml`, `bag/metadata.yaml` and an `.mcap`; `run.yaml` downloaded through
`/api/files/` byte for byte; and 404 for a path that climbs from that run into another run's real `run.yaml`, for a
file not listed, and for a run that does not exist. Made red (2026-11-27): with the timed stop removed (`still running
33 s after it started`), and with file paths joined without comparing them with the list (`..%2F..._dashboard%2Frun.yaml
gave status 200`). Seen to fail (2026-11-16), each for a real fault since fixed: `only 37
history points overlap the 6.0 s` (the node decoded every 100 Hz message in Python and fell behind: its
history got about 6 points a second, not 20), and `/dynamic_joint_states has 122 messages` (a 4 s
recording; the recorder needs about 3 s to find the topics). **A thin margin, seen 2026-11-27:** the history overlap swings between
about 60 and 120 points from run to run in the container (old and new dashboard alike), and twice fell to 38 and 39,
under the limit of 40, right after heavy runs ([journal](../journal/2026-11-27-screen-recording-storage.md)). The
cause is not found; a FAIL there is not proof the dashboard is wrong, and not proof it is right. How the page looks is not checked here; it
was looked at once in a browser with made-up data.

It cannot show anything about the Pi: not that recording or the dashboard work there, and not what they
cost the control loop or the SD card.

**The Foxglove part** (since 2026-11-16; the battery layout since 2026-11-27) runs `sim/check_foxglove_layout.py`
on both layouts in `foxglove/`: `foxglove_bridge` accepts a connection, and every signal a layout names is a
published topic with that field. The battery layout's two battery topics have no publisher in the simulation (the
battery monitor is an optional extra), so for those only the field names are checked, against `BatteryState`. It
cannot show that Foxglove imports or draws the layouts: they have never been opened in Foxglove.

`tools/record_run_test.py` (host, 3 checks, no ROS) covers the folder name, the
contents of `run.yaml` and the refusal to record on a nearly full disk.

### The host unit test of the plant model (not a tier)

`tools/sim_plant_model_test.cpp` tests `SimPlantModel.hpp`, the physics inside `SimPlant`, against the
numbers in [sim-plant.md §7.1](sim-plant.md). It needs only a C++17 compiler, no ROS. From the repo
root:

```bash
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/hardware/sim/include \
    -I rocko_env/rocko_env/hardware/sensors/bno055/include \
    tools/sim_plant_model_test.cpp -o /tmp/sim_plant_model_test && /tmp/sim_plant_model_test
```

Success is the line `all SimPlantModel tests passed` and exit status 0 (80 `ok` lines on 2026-11-02; every
check prints `ok` or `FAIL`). It is **not a tier** and **no script runs it**, so nothing makes anyone run it. It
checks that the model computes what its specification says, with the estimated parameters. It cannot
check that the specification matches the robot.

### The 3D physics: `SIM_PHYSICS=mujoco` (Tier 3) and its host test (not a tier)

Since 2027-01-01 `SIM_PHYSICS=mujoco ./verify_sim.sh` (and `... scenarios`) runs the same Tier 3 checks, with the same
thresholds, on MuJoCo's 3D physics instead of the planar model. Needs `ros-jazzy-mujoco-vendor`. It proves no more about
the robot than the planar run does. Only here, `scenarios` also has **T**: turn on the spot for 3 s, then stop
([H-14](../claude-analysis/balance-loop-findings.md)). It was made red by putting the stock `pid_controller` back
(H-14 has the numbers). Its limits are at the top of `verify_sim.sh`.

`tools/run_mujoco_plant_test.sh` compares the 3D model with the planar one and checks turning, slip, landing and the CAD's shapes and inertia. Exit 0
passes, 1 fails, 2 means no MuJoCo here. It was made red five ways (wheels swapped, belt ratio left out, friction ignored,
no IMU delay, centre-of-mass height ignored: [journal](../journal/2027-01-01-mujoco-3d-sim.md)), and two more for the CAD parts
([journal](../journal/2027-01-01-mujoco-cad-shapes.md)). What the model is:
[mujoco-plant.md](mujoco-plant.md). Known red since 2027-01-01: `S1` on
3D physics ([why](mujoco-plant.md#what-was-checked)).

### The host tests of the stage 4 safeguards (not tiers)

Six more tests need no ROS and run on the laptop or in the container, from the repo root. Each
prints its own success line and exits non-zero when a check fails. `tools/run_ladder.sh` runs every
`tools/*_test.py` and `tools/*_test.cpp`; nothing else does.

```bash
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/controllers/add_feedforward/include \
    tools/tipover_latch_test.cpp -o /tmp/tipover_latch_test && /tmp/tipover_latch_test      # all TipoverLatch tests passed
python3 -I tools/teleop_watchdog_test.py
python3 -I tools/tank_teleop_test.py
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/hardware/sensors/bno055/include \
    tools/imu_snapshot_check_test.cpp -o /tmp/imu_snapshot_check_test && /tmp/imu_snapshot_check_test   # all ImuSnapshotCheck tests passed
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/controllers/add_feedforward/include \
    tools/zero_commands_test.cpp -o /tmp/zero_commands_test && /tmp/zero_commands_test        # all ZeroCommands tests passed
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/hardware/motors/include \
    tools/wheel_encoder_test.cpp -o /tmp/wheel_encoder_test && /tmp/wheel_encoder_test        # all WheelEncoder tests passed
g++ -std=c++17 -Wall -Wextra -I rocko_env/rocko_env/controllers/add_feedforward/include \
    tools/feedforward_timeout_test.cpp -o /tmp/feedforward_timeout_test && /tmp/feedforward_timeout_test   # all FeedforwardTimeout tests passed
```

| Test | Checks | Cannot show |
| --- | --- | --- |
| `tools/tipover_latch_test.cpp` (12 test functions) | `TipoverLatch.hpp`, the trip and re-arm decision of finding H-4: trips above the limit and not at it; a NaN pitch neither trips nor re-arms; no automatic re-arm; a re-arm needs a request **and** `\|pitch\|` at or below the re-arm band (`rearm_max_pitch_deg`, 10 deg in the test), so a pitch between the band and the limit is refused; `is_valid_rearm_max` accepts only a value above 0 and below the limit; a request is used up by the next update; a limit of 0 or NaN disables it | That `AddFeedforwardController` calls it correctly (the sim check H4 looks at that), the IMU, the motors, the robot |
| `tools/teleop_watchdog_test.py` (18 checks) | `CommandWatchdog` and the command path of `DiffDriveController.py`, loaded with stand-ins for `rclpy` and a fake clock: the forward command is ramped (finding H-13: at most `max_linear_accel_m_s2` x 10 ms per cycle, arriving exactly on the command; a time-out is a step to zero and driving resumes from zero; the turn command is not ramped; a command that is not finite is dropped and does not feed the watchdog; red on 3 deliberate breaks, 2026-11-16); age counted from a command's arrival on a monotonic clock; the velocity reference and feedforwards are published as zero past the timeout and publishing never stops; log and `Bool` topic change only on a transition (the old laptop node `Joystick.py` and its tests were removed 2026-11-26; the gamepad side is in `balance_teleop_test.py` and `tank_teleop_test.py`) | ROS timing, DDS, the joy node, the robot |
| `tools/tank_teleop_test.py` | Tank mode's USB-controller teleop, no ROS (stand-ins for `rclpy`, a fake clock): the shared `teleop/gamepad.py` (the `/joy` layout: left Y 1, right X 2, and LB 9, RB 10, LT 4, RT 5, which feed the supervisor's combos; the 0.25 s silence timeout; `shape()` deadzone without a jump, full stick = 1, expo, clamping, NaN and inf = 0, `min_output`; `mix()` never above `max_speed` and keeps the turn) and `TankTeleop.py` (zero while `/rocko/state` says disabled, in another mode or is missing; zero with no `/joy` or past the timeout; zero after an enable until both sticks re-centre; buttons ignored; full left stick up = 15 m/s, right stick right = a right turn, both together within full wheel speed; bad parameters fall back; a stamped command and the enabled flag are published); the wheel separation equals the tank YAML's; the launch-file checks. The gate checks are shared with `tools/balance_teleop_test.py`. Results and deliberate breaks: [journal 2026-11-23](../journal/2026-11-23-robot-supervisor.md) | The `joy` node, SDL, the 8BitDo and its signs, ROS timing, `diff_drive_controller`, the robot |
| `tools/feedforward_timeout_test.cpp` (7 test functions) | `FeedforwardTimeout.hpp`, the age decision of finding H-11: nothing arrived gives 0.0 and is not a time-out; a value is used up to and at the 200 ms limit and is 0.0 one nanosecond past it, logged once (`just_timed_out()` is true for one update only); a fresh message after a time-out is used at once; a steady 100 Hz stream never times out; a stamp a little later than the loop's `now` counts as age 0; a real value of 0.0 is not confused with "none" | That the controller calls it, that its subscription callback stamps the message, DDS delivery, the clock on the Pi, that 200 ms is a good limit |
| `tools/imu_snapshot_check_test.cpp` (9 test functions) | `ImuSnapshotCheck.hpp`, the rule the IMU plugin applies to each 12-byte BNO055 burst (findings C-1, C-2, H-3, H-6; [how the IMU is read](imu-i2c-read.md)): the offset is added to pitch and the rate is sign x gyro[axis]; a still gyro (0, 0, 0) is accepted; an all-equal (start-up, all-zero) block, a non-decoded burst, angles beyond 180/360 deg (offset included) and a pitch rate beyond 2000 deg/s on the chosen axis reject the WHOLE sample and leave the output untouched; a bad axis or sign is refused; the pitch-jump check (`pitch_step_plausible`: a 32 deg step in one still cycle is rejected, a real 300 deg/s fall is not, only the last rate sets the allowance, a rate step of 256 deg/s in 10 ms is rejected, no check after a 0.1 s gap). Red on 9 deliberate breaks (2026-11-24) | The I2C transaction, the BNO055's register map and start-up, timing, anything on the robot |
| `tools/zero_commands_test.cpp` (4 test functions) | `ZeroCommands.hpp`, the zero-on-deactivate of `AddFeedforwardController` (row 4.14): every interface is tried even after one fails, and the count of failed writes is returned (which makes `on_deactivate` return `ERROR`). Red on 2 deliberate breaks (2026-11-24) | That `on_deactivate` returns `ERROR` on a non-zero count, and what `controller_manager` then does (read from the code; the failure cannot be provoked on the mock) |
| `tools/wheel_encoder_test.cpp` (10 test functions) | `WheelEncoder.hpp`, the arithmetic of the motor plugin's encoder counting (finding C-1, encoder half; [how the encoders are read](encoders-in-cpp.md)): the quadrature table equals the Python `Encoder` library's in all 16 cases; 4 counts per A/B cycle, the sign reverses with direction and with A and B swapped; the scale equals `QuadEncoders.py`'s 145 x 1.355 counts per turn at 0.06 m; the speed filter (first cycle 0.0, a steady speed read in full, the same speed at 10 and 20 ms cycles, alpha 0.05 after one cycle, a zero, negative or NaN period holds the speed and keeps the reference, reset). Red on 5 deliberate breaks (2026-11-24) | The GPIO interrupts, WiringPi's threads, the pin numbers, missed edges, that the plugin calls it, the robot |

### The checks of the robot extras (not tiers)

The status screen, buzzer and battery monitor ([robot-extras.md](robot-extras.md)), beyond section 12 of the supervisor
check above. All three run in `tools/run_ladder.sh`; how many checks, and the deliberate breaks that turned them red,
are in the journals ([the extras](../journal/2026-11-27-robot-extras.md), [the 50 Hz battery
readings](../journal/2026-11-27-battery-50hz.md)).

| Check | Checks | Cannot show |
| --- | --- | --- |
| `tools/extras_test.py` (host, no ROS) | `battery.py`: the INA226 register arithmetic, the charge table, the smoothing, the levels with their hysteresis, the enable rule (unknown allowed, at `CRITICAL_V` refused); `sounds.py`: each event plays once, on the change, and not while disabled for a silent gamepad; `health.py`: a report older than 5 s reads NOT RUNNING; `screen_layout.py`: the colours, unknown values shown as unknown, the main, System and Record pages fit, the storage line (red below the recorder's minimum), the record button's label and colour, the touch quarters; the `/proc` parsers | The I²C, PWM, framebuffer and touch I/O; the panel driver on a Pi 5; the real battery's voltage curve |
| `tools/battery_monitor_check.py` (container, needs ROS) | The real `BatteryMonitor` node against a fake INA226: every reading goes out on `/rocko/battery_raw` at roughly the sample rate (at least 60 % of the nominal count), unsmoothed, with rising stamps; `/rocko/battery` still once a second; one failed and one implausible reading are skipped and counted, the monitor staying OK; a second with no good reading reports WARN and publishes no smoothed voltage; readings failing for `GIVE_UP_AFTER_S` turn it to ERROR with the cause; a TI chip with another die ID (an INA228's) is refused | The real chip and the software I²C bus; whether 50 Hz is reached on the Pi, and what it costs there |
| `tools/screen_render_check.py` (container, where Pillow is) | Every page draws at 480 x 320 for an enabled, a disabled and an unknown robot, with the top strip green, red or grey, and the record button red while recording; the RGB565 conversion matches the formula, low byte first. It writes the pictures for a person to look at | How the panel shows them (colour order, rotation), the touch, the CPU cost on the Pi |

The supervisor's flat-battery rule is also in `tools/supervisor_state_machine_test.py`.

### The host test of the Pi helper scripts (not a tier)

`pi/launch.sh`, `pi/rocko_shell.sh`, `pi/rocko_run.sh` and `pi/rocko_env.sh` run the robot's launches
as root with the right environment ([the guide](../guides/run-on-the-pi.md)). One test needs no ROS and
no robot and runs on the laptop, in the container, or on the Pi, from the repo root. `tools/run_ladder.sh`
runs it.

```bash
bash tools/pi_scripts_test.sh                                                               # prints "N passed, 0 failed"
```

| Test | Checks | Cannot show |
| --- | --- | --- |
| `tools/pi_scripts_test.sh` | The scripts against a fake ROS setup file, a fake `ros2` and a fake `sudo` that, like the real one, drops the caller's environment: sourcing `rocko_env.sh` sets ROS, the venv, the workspace overlay and `ROS_DOMAIN_ID` 17 and `cd`s to the workspace, and a missing venv or build is reported, not fatal; `rocko_run.sh` goes through `sudo env`, hands the root environment the caller's venv, the domain and `PYTHONDONTWRITEBYTECODE=1`, passes the command and its exit status through, and refuses an empty command; `rocko_shell.sh` starts an interactive `bash --norc` through `rocko_run.sh` and `sudo`; `launch.sh tank` and `balance` choose the right launch file, keep the caller's arguments, add `log_root:=$HOME/rocko_logs` unless one is given, and refuse an unknown mode before touching `sudo`; `launch.sh` and `rocko_run.sh` refuse to run under `sudo` (root with `SUDO_USER` set, where `$HOME` would be `/root`); `build_ros.sh` takes the checkout as the workspace when `ROS2_WS` is unset (rosdep searches the two package folders) and `ROS2_WS` plus its `src/` otherwise. Red on 7 deliberate breaks (sudo dropped, tank mapped to the balance file, the domain not exported, `build_ros.sh` back to `~/ros2_ws`, the venv not handed to root, the `log_root` default dropped, the sudo guard removed), 2026-11-19. Ran on macOS bash 3.2 and in the container (bash 5.2) | That the real `sudo` accepts the calls, that root can read the venv, that a ROS 2 command run as root sees the launch run as root, that WiringPi then works. Not run on the Pi |

### The doc link and index scan (not a tier)

`python3 -I tools/check_doc_links.py`, run by `tools/run_ladder.sh` (also with `--host`), on the laptop. It checks
that every relative link and `#anchor` in `docs/`, `README.md`, `CLAUDE.md` and `.claude/` points at a file and a
heading that exist. Since 2026-11-26 it also checks that every dated journal entry and every numbered proposal is
linked from its folder's `README.md` index. That half was red on its first run: seven journal entries had dropped
out of the journal index unnoticed ([journal](../journal/2026-11-26-repo-tidy.md)). It prints
`files N links N broken N unindexed N`. It cannot show that a link goes to the *right* page, or that a page is true.

### What a pass proves, and what it cannot show

| Tier | A pass proves | It cannot show |
| --- | --- | --- |
| 0 | The URDF expands and parses in seven expansions (balancing and tank, mock off and on, plus balancing with `use_sim_plant:=true`, without and with `use_mock_hardware:=true`, where the sim must win, plus tank mode asked for `use_sim_plant:=true`, which tank mode ignores by design), and each holds the right hardware: the two real motor plugins (and the IMU, in balancing mode) when the mock is off, exactly one `MockRocko` system when it is on, exactly one `SimPlant` system (`SimRocko`) and nothing else for the sim, and still the two real motor plugins and no `SimPlant` for the tank request; no plugin of any other kind; and the mock exports exactly the same interfaces (joints, sensors and gpio; a duplicate counts as a difference) as the real hardware, and so does the sim: 14 in balancing mode (the 12 of before plus a `pitch_rate` state on each wheel joint, finding H-6), 6 in tank mode. A pass prints 12 `ok` lines at the left margin (four more, indented, come from the config check below) and `PASS`. `sim/check_sim_config.py` also checks that `rocko_sim_controllers.yaml` equals `rocko_controllers.yaml` in everything except the `gains` maps and one allowed difference named in the script (`INTENTIONAL_WIRING_DIFFERENCES`: the sim's `pitch_pid_controller` has `reference_and_state_interfaces: ["pitch", "pitch_rate"]`, the hardware file `["pitch"]`; the entry fails if either file stops having exactly those values) (values compared with their type, so `100` and `100.0` differ; 17 wiring values equal plus 1 allowed difference on 2026-11-02); that in both files each controller's `gains` keys are exactly its `dof_names` and every `gains` key other than the tunable numbers (`p`, `i`, `d`, the clamps, `feedforward_gain`) is equal; that every simulator setting's default is the same in `SimPlantModel.hpp`, `rocko.urdf.xacro` and (for the settings in its `SIM_ARGUMENTS`) `rocko_sim.launch.py`, that each `<param>` in `rocko.ros2_control.xacro` is wired to the xacro arg of the same name, and that an `int` setting is written as an integer; and that the IMU fault limit the sim copies equals `BNO055.hpp`'s. The guard hook blocks what it should and passes what it should. The git hooks in `.githooks/`, installed by copy in a throwaway repository, refuse and allow what they should | That anything compiles or runs. That the git hooks are installed in your clone |
| host unit test (not a tier) | The counting logic of `ImuFaultTracker`: it trips at exactly the consecutive limit and not before; a good read clears the run; a sensor that alternates 4 bad and 1 good reads, which never reaches the consecutive limit, trips the 10-of-20 window; the window clears after 20 good reads; the total count is never reset; one bad read in ten never trips it; a custom window limit is honoured | That `BNO055.cpp` calls it correctly, that the limits are right for the robot, or anything about the sensor, timing or physics |
| host unit test of the BNO055 UART framing (not a tier) | `Bno055UartProtocol.hpp`, in 11 test functions and 389 checks: the read request is `AA 01 14 0C` and a 0-byte read is refused; the write request's bytes, and its refusals; a good 14-byte reply decodes to exact gyro (deg/s, 16 LSB each) and Euler (deg, 16 LSB each) values, negative ones and the int16 extremes included (low byte first, two's complement); every `0xEE` status gives a device error with that status; every truncation, an extra byte, a wrong first byte (all 256 tried: only `0xBB` is accepted) and a wrong length byte are refused; on every failure all six values are NaN and the snapshot is invalid | That the frame bytes, status codes, register addresses or scale factors match the real BNO055 (written from memory, marked UNVERIFIED); termios, timing, the sensor's reply delay; which field is the robot's pitch; anything a plugin does (none uses it) |
| compile-only (not a tier) | `Motor12VoltQuadEncoder.cpp` parses, every name resolves, every call matches a declared signature, and the ROS 2 headers it uses exist in Jazzy. First run, 2026-10-31, on the unmodified file: pass. Rerun on the edited file (the new `write()`, review round 2): pass. It was not made to fail on the new `write()` | That the real WiringPi signatures match: the stubs are copied by hand, so a stub that differs from the real header would hide a mistake. That it links, runs, behaves, is fast enough, or builds on a Pi |
| 1 | `rocko_interfaces` and `rocko_env` compile and link; declared dependencies install | Anything about **`Motor12VoltQuadEncoder.cpp`** (left out off-Pi: it needs WiringPi; only the compile-only check above type-checks it). Anything at runtime |
| 2 | Every controller **the launch file spawns** (the four cascade controllers in balancing mode; the diff-drive controller and joint-state broadcaster in tank mode) loads against the mock, claims interfaces the hardware layer exports, chains, activates and stays active; `DiffDriveController.py`, `BalanceTeleop.py` and `TankTeleop.py` have not crashed. It refuses to run while another controller manager is up, so it cannot be fooled by a leftover one | **Physics.** The mock echoes each command back as a state and holds pitch at 0.0, so a controller that would drop the robot on the floor passes just the same. It does not start every controller named in the YAML, and it skips the IMU and encoder nodes |
| host unit test of the plant (not a tier) | `SimPlantModel` computes what [sim-plant.md §7.1](sim-plant.md) says: the falling pole is 8.59149 s^-1 (expected 8.5915); the fall from 2 to 35 deg with no torque takes 0.427297 s (expected 0.4273); through the 100 Hz loop with a 20 ms IMU delay it takes 0.45 s; plus the motor, delay-buffer, `write()` copy, IMU-fault and parameter-validation rules, in 80 checks, including the stage 4 pitch-rate rules (the rate is the current lean rate with no IMU delay, and a failed read holds the rate like the angle) | That the specification matches the robot. Every physical parameter is an estimate, so a pass says the code does what the document says, not that either is true |
| host unit test of the tipover latch (not a tier) | `TipoverLatch` makes the H-4 decision as specified, in 12 test functions: trips for `\|pitch\|` above 35 deg and not at it, forward or backward; a NaN pitch neither trips nor re-arms; it stays tripped after the pitch comes back; a re-arm is refused while past the limit or between the 10 deg re-arm band and the limit, and accepted inside the band; the re-arm band must be above 0 and below the limit; a request sent while armed is not kept for a later trip; a limit of 0 or NaN disables it; `reset()` re-arms and drops a pending request | That the controller calls it correctly, that 35 deg is a good angle, anything about the IMU, the motors or the robot |
| host tests of the watchdog (not tiers) | `CommandWatchdog` counts age from a command's arrival on a monotonic clock, treats "no command yet" and a NaN timeout as expired, and `DiffDriveController` then publishes a zero reference and zero feedforwards without ever stopping, logging and publishing the `Bool` only on a change (with stand-ins for `rclpy`; the count is in the host-test table above); a separate test (`imu_node_test.py`) checks that by default (`read_pitch_rate` false, finding M-7) the gyro is never read and the rate is NaN, that with it on a bad gyro value or a rate beyond +/-2000 deg/s makes only the rate NaN, and that a still gyro is a real reading | Real ROS timing and DDS (the C3 sim check looks at those), a real TCP link and gamepad, the laptop-to-Pi path, the robot |
| 3 (built, with the limits in the status table) | `verify_sim.sh`: the four cascade controllers and `joint_state_broadcaster` load against `SimPlant` unchanged and go active with all 14 interfaces; with no wheel command the simulated pitch does not move (0.0000 deg measured, limit 0.01); with a 5 rad/s feedforward it moves at least 0.5 deg (it moved 0.06 s after release, by 60.23 deg in the latest stage 3 run; that figure varies from run to run and only the >= 0.5 deg threshold matters, so the pitch responds to the wheels); with the motors producing no torque it passes 35 deg within 0.48 s of starting to fall (0.440, 0.432 and 0.430 s measured; the model alone gives 0.4273 s). **Stage 4 checks, in the model only:** *H4* started at 40 deg, both controllers log `TIPOVER CUTOFF TRIPPED` in the first cycle they wrote, all 801 of 801 commands written while `\|pitch\| > 35 deg` were exactly `0.0`, a re-arm sent at 60.1 deg was refused (the first version of the check; it now sends one `/tipover_rearm` message and requires both controllers to refuse it, and it passed that way), and the controllers stayed active. *C3* with a fake gamepad at 20 Hz for 2 s: `command_timed_out` went `False` 0.014 s after the first command and `True` 0.207 s after the last (allowed window 0.2 to 0.3 s); the velocity reference was `[0.05, 0.05]` in 195 of 195 messages while driven and exactly `[0, 0]` in 170 of 170 afterwards; the controllers stayed active and 170 plant samples arrived after the timeout. *C2* from a 2 deg start: a 0.03 s outage (3 reads) gave no `ERROR` and no `0.0` or NaN pitch sample (a held value shows as a run of 5 identical samples); a 0.2 s outage made `SimPlant`'s `read()` return `ERROR` and `controller_manager` 4.48.1 then did what the paragraph after this table describes, with 0 samples of `0.0` or NaN pitch. *H6* over 600 pairs, `feedback_dot` equalled the exported `pitch_rate` exactly (largest 46 deg/s) and `error_dot` was `-feedback_dot`. *FF* (2026-11-03, round 4; timed from each wheel's last message sent since the flakiness fix below, 0.19 to 0.5 s): after the publishers were killed both wheels logged the time-out once and the controllers stayed active. **C3 and FF flakiness, cause found (2026-11-03):** the checking processes (Python ROS nodes) sometimes stop for about a third of a second in the container (0.327 to 0.372 s measured; in 5 of 40 FF runs two separate publisher processes stopped at the same moment; a ROS-free loop never did; cause inside the ROS 2 / Fast DDS stack, not found). The old C3 timed what it saw by *arrival*, so a stall looked like a watchdog fault: as it was, it failed 1 of 10 runs, and 1 of 10 against a build with the H-11 age limit off. Both checks now judge DDS *send* timestamps, C3 judges every gap between its commands, and FF times from each wheel's last message sent: C3 20 of 20 and FF 20 of 20 green, both red on their deliberate breaks. **C3 flakes again (seen 2026-11-04, stage 5c-2):** 4 failures in 15 runs, a new way: `command_timed_out went True only 0.15-0.16 s after a command, sooner than the 0.2 s timeout`; 1 of 8 with `verify_sim.sh` and the sim launch file as they were before stage 5c-2, so not caused by it. Cause not shown, not fixed ([stage 5c-2 journal](../journal/2026-11-03-stage5c2-sweep.md#3-after-the-sweep)). **Cause found and fixed (2026-11-07):** two more places the same ~0.3 s stalls happen, neither a watchdog fault: a `publish()` call that blocks after the middleware stamped the command (0.30 s measured; an independent listener got the command 0.30 s after its stamp), and `DiffDriveController` itself stopping (its timer did not run, then it ran before the waiting commands). C3 now counts a command only once its `publish()` returned and the node has run two cycles since; 20 of 20 green (two of them with a 0.30-0.33 s `publish()` block the old rule would have failed), red on the three breaks ([journal](../journal/2026-11-07-c3-v-verifier-noise.md#2-check-c3-two-causes-both-delays-c3-could-not-see)). Details: [journal](../journal/2026-11-03-c3-ff-flaky-checks.md). Whether a Pi shows such stalls is not known | **Everything the model omits** (backlash, PWM aliasing, battery sag, the floor, turning; see [sim-plant.md §6](sim-plant.md)), and **everything that was estimated**: mass, centre-of-mass height, inertia, motor constants, IMU delay, wheel radius. Nothing measured. Whether the real robot balances. The scenarios that ask whether a controller *holds* the simulated robot up (`verify_sim.sh scenarios`) pass with the tuned sim gains of stage 5c-1, which only says the cascade balances in simulation under an estimated model and an assumed encoder sign, V narrowly; S2b shows a sign error in the pitch loop is caught in the model, not on the robot. For the safeguards: that 200 ms is a good feedforward age limit (a proposal), whether `DiffDriveController.py` really dies in practice, and what zeroing a turn's feedforward does to a leaning robot; nothing about the Pi, the motor plugin or the real IMU node; that 35 deg, 10 deg and 0.2 s are right (all are proposals); the 10 to 35 deg re-arm band (host test only); an accepted re-arm; what the cutoff does to the integrators upstream of it (finding H-10); that the cutoff can trip at all if the IMU node stops answering (C-1); a frozen IMU that holds a safe-looking value (H-9); the plugin's separate handling of the gyro rate (the sim ties the rate to the pitch); the sim sends H6's rate with no delay, so it shows the wiring and not the benefit. A pass is a statement about a model |
| 4 | Whether the robot actually balances | — |

**Measured, not assumed:** in the mock the pitch controller's `feedback` is exactly `0.0` (not NaN)
and it computes every cycle — Jazzy's `GenericSystem` zero-fills non-standard state interfaces. To
see it: start `rocko.launch.py use_mock_hardware:=true` in the container, then run
`ros2 topic echo /pitch_pid_controller/controller_state --once` and read `feedback`.

**What `controller_manager` did after a long IMU outage (check C2 long, observed 2026-11-02, Jazzy
`controller_manager` 4.48.1, in the container, with `SimPlant`).** `read()` returned `ERROR`, and the
log then held `Deactivating following hardware components ... [ SimRocko ]`, so the whole hardware
component was deactivated. All five controllers, `joint_state_broadcaster` included, were deactivated
too, with `Not acceptable command interfaces combination` and `Error while attempting mode switch
when deactivating controllers in read cycle!` logged along the way. The end state: every controller
`inactive`, `SimRocko` `unconfigured`, and not one exported pitch sample of `0.0` or NaN. This answers a
question that three review rounds had left open ("what does `controller_manager` do after an `ERROR`?")
**for this one component in this one version**. It does **not** show what the motors do on the robot:
there the IMU is its own component (the IMU plugin) and the motor plugin is another, so what the
manager deactivates after an IMU `ERROR`, and whether the motor plugin keeps calling `write()`, is not
shown by this run (finding [H-7](../claude-analysis/balance-loop-findings.md#h-7--the-motors-keep-their-last-command-when-the-cascade-stops)
stays partly mitigated and unconfirmed on hardware). Which controllers `controller_manager` deactivates
when only the IMU component fails, and whether `AddFeedforwardController::on_deactivate` then writes
`0.0` to a live motor plugin, can only be seen with the real hardware layout (a Pi) or a sim that splits
the plant in two (neither exists).

## Evidence that the tiers can fail

A tier is not "built" until it has been seen to fail on something deliberately broken, **for the right
reason**. (Several of the controls below first failed for the *wrong* reason, or did not fail at all, and were
fixed; see the journal.)

| Tier | Break | Result |
| --- | --- | --- |
| 2 | Delete the `pitch` state interface from the mock block | `FAIL`, exit 1: `state interface 'left_wheel_joint/pitch' is not exported`, all four controllers `inactive` |
| 2 | Remove the executable bit from `Joystick.py` (removed since) | `FAIL`, exit 1: `node Joystick.py crashed` |
| 2 | (2026-11-26) `raise RuntimeError` at the top of `BalanceTeleop.py`, the node that replaced it in the crash list | `FAIL (balance, mock hardware)`: `node BalanceTeleop.py crashed` |
| compile-only | Break a copy of `Motor12VoltQuadEncoder.cpp` in the container's `/tmp` and pass it as the script's argument: put a string where an `int` is expected; delete a `;`; remove `#include <softPwm.h>`; misspell `HW_IF_VELOCITY` as `HW_IF_VELOCIT` | each `FAIL (compile-only)`, exit 1, for the right reason: `invalid conversion from const char* to int`; `expected ';' before 'return'`; `softPwmCreate was not declared`; `not a member of hardware_interface`. The unmodified file passes with exit 0 |
| host unit test | Three deliberate breaks to `ImuFaultTracker.hpp`, one at a time: disable the windowed trip; change `>=` to `>` in a limit test; make a good read stop clearing the consecutive run | each went red on a named assertion, and the unbroken header passes with `all ImuFaultTracker tests passed` |
| host unit test of the BNO055 UART framing (2026-11-07) | Five scratch copies of `Bno055UartProtocol.hpp`, one break each: Euler scale 16 → 100 LSB/deg; low and high byte swapped; the first-byte (header) check removed; no two's complement; an oversized frame accepted | red each time, exit 1: 6, 14, 265, 7 and 2 of 388 checks failed (first failures: `heading_deg == 359.9375`; `gyro_x_deg_s == 1.5`; `status == kBadHeader`; `gyro_y_deg_s == -2.0625`; `status == kTooLong`; counts from when there were 388 checks). The real header: 388 of 388. A sixth break (2026-11-08, after review: `device_status` also set for an `0xEE` frame with an extra byte) failed 1 of 389, `e.device_status == 0`; the real header: 389 of 389 |
| 1 | `build_ros.sh` with the flag `OFF` where there is no WiringPi | CMake `WiringPi not found`, then `ERROR: colcon build failed`, **exit 1**, no `Done!`; the next normal run recovers (its explicit `-D` overrides the cached value) |
| 1 | Skip flag `ON` while a (fake) `libwiringPi` is present | CMake stops: `ROCKO_SKIP_WIRINGPI=ON, but WiringPi IS installed here`, exit 1 |
| 1 | Skip flag `OFF` with a (fake) `libwiringPi` present — the Pi path | Configures with 0 CMake errors and compiles `Motor12VoltQuadEncoder.cpp`, which then fails on the missing `wiringPi.h` as it must off-Pi. This shows the Pi branch is taken; it is **not** a Pi build |
| 0 | Swap the mock block's `xacro:if` for `xacro:unless` | `verify_urdf.sh` `FAIL`, exit 1: the real-mode description holds a mock (`mock=1`) and the mock-mode one holds nothing (`mock=0`) |
| 0 | Delete one `yaw` state from the mock block | `verify_urdf.sh` `FAIL`, exit 1, from the parity check: `< left_wheel_joint state yaw` (real has it, mock does not) |
| 0 | Give only the mock a `<sensor>`; make the real hardware export an interface twice; put a third plugin in the mock block | each `FAIL`, exit 1 (`> sensor mock_only state orientation`; `< joint left_wheel_joint state velocity`; `plugins=2`) |
| 2 | Start a mock launch, then run `verify_mock.sh` | `ERROR: a controller_manager (ros2_control_node) is already running`, exit 2 |
| pre | Run `check_container_mount.sh` from a real git worktree while the container mounts the main checkout | `FAIL`, exit 1, with the fix. After the printed `up -d --force-recreate` from the worktree: `ok` from the worktree and `FAIL` from the main checkout. After the same from the main checkout: `ok` again |
| pre | Delete that worktree and make a new one at the same path, so the container still mounts the deleted folder | `FAIL`, exit 1. Plain `up -d` prints `Running` and the check still fails; only `up -d --force-recreate` fixes it |
| pre | Run it with no container (`COMPOSE_PROJECT_NAME=zzz`), with no `docker` on `PATH`, and through a symlink | exit 2 each time, with a message that names the real cause |
| pre | Send SIGINT, SIGTERM and SIGHUP to the script's process group while a stand-in `docker` hangs; then SIGKILL | the marker file is removed for the first three; SIGKILL leaves it, which `.gitignore` covers |
| 1 | Append a comment to `AddFeedforwardController.cpp`, build, restore the original with its older timestamp, build again | the second build recompiles nothing: build output from another checkout can survive a switch, so `check_container_mount.sh` printing `ok` is not enough |
| 0 | Reintroduce, one at a time, 28 bugs into a copy of the hook (among them `fault` matching `default`, a crash instead of failing closed, no case-folding, no symlink resolution, CRLF not normalised, comments not stripped, YAML compared case-insensitively or with its indentation ignored, a gain judged as a token instead of a whole line, an unmatched edit waved through, the Edit tool's newline-eating not modelled, a quadratic comment scan) | The hook test suite goes red for each: 28 of 28. It has 80 hook cases (79 on a case-sensitive filesystem such as Linux or WSL2, which skips the one case about differently-cased paths) plus a check that `settings.json` wires the hook up, and asserts the exit status as well as the decision. Rerun the mutation check with `.claude/hooks/mutation-check-guard.py` |
| 0 | Break each of twelve checks in `.githooks/pre-commit` and `pre-push` one at a time in a copy, with `.githooks/mutation-check.py`, which first runs the unbroken test and stops if that is red (any ref name allowed, a ref matched by its ending, any remote allowed, a deletion not recognised, no fast-forward check, a refusal only when we have the remote's commit, a refusal that forgets its `exit 1`, the person's `ROCKO_HUMAN=1` escape removed, or any value of it accepted, in each file as it applies; `main` not detected) | `.githooks/test-git-hooks.sh` goes red for each (between 1 and 11 cases). Several things first passed for the wrong reason and were fixed: a push that *git* refused counted as the hook's work, the mutation check printed PASS with a red baseline, and the test would have acted on a real repository had `GIT_DIR` (or `git -c` settings) been set (without the fix, in a copy, pointed at a stand-in repository, it committed to it, added a remote to its config and pushed several refs to its remote). 24 cases in a throwaway repository and remote. The hooks are installed by copying into `.git/hooks`: `core.hooksPath .githooks` stops working on a branch without the folder (a commit and a push of `main` went through). git 2.48.1 on macOS |
| host unit test of the plant | Two deliberate breaks to `SimPlantModel.hpp`, one at a time: flip the sign of the body torque; drop gravity | `tools/sim_plant_model_test.cpp` goes red on 9 checks and on 22 checks respectively; restored, it passes with `all SimPlantModel tests passed` |
| 3 | In the `SimPlant` plugin, freeze the pitch it reports | `verify_sim.sh` `FAIL`, exit 1: the S1 command run moved 0.0000 deg (needs 0.5), and S2a never reached 35 deg. Restored: `PASS`, exit 0 |
| 3 | In the plugin, ignore `disable_torque` | `verify_sim.sh` `FAIL`, exit 1: S2a never reached 35 deg (the pitch peaked at 2.92 deg), and 16 checks in the unit test failed. Restored: `PASS` |
| 0 | Leave the `roll` state out of the sim's `<ros2_control>` block | `verify_urdf.sh` `FAIL`, exit 1, from the sim-versus-real interface comparison |
| 0 | Put the real block's old condition back (so the real motors and IMU are also in the `use_sim_plant:=true` description) | `verify_urdf.sh` `FAIL`, exit 1: `plugins=4` in the `rocko sim=true` expansion, where exactly 1 is expected |
| 0 | Break the sim config in copies, one at a time: rename a `gains` key in the sim YAML; delete a `gains` map; add `angle_wraparound: true` to one; write `update_rate: 100.0`; wire `<param name="imu_delay_ms">` to `$(arg imu_delay_max_ms)`; give `belt_ratio` a literal; write `imu_delay_ms` as `20.0` in the xacro or the launch file | `sim/check_sim_config.py` `FAIL`, exit 1, each time with a line naming the cause. Changing only `p`, `i`, `d` and the clamp numbers in the sim YAML still passes (exit 0) (true when written, 2026-10-31; since 2026-11-03 only the `SIM_TUNED_GAINS` entries may change, next row) |
| 0 | 2026-11-03, the gains check (stage 5c-1), in scratch copies (`--root`): in the sim YAML change velocity `d` (not tuned), one `i_clamp_max`, pitch `i`, pitch `d` on one joint only, velocity `p` to the string `"20"`; in the hardware YAML change pitch `d` (tuned in the sim) and velocity `d`; plus `update_rate: 200`, `pitch_rate` renamed, the velocity loop reading `pitch`, `angle_wraparound: true` | `sim/check_sim_config.py` `FAIL`, exit 1, each with a line naming the key (the hardware pitch `d` line says the sim gains were tuned against 0.1). Control: pitch `d` 0.8 on both joints of the sim YAML passes (exit 0). Commands and output: [stage 5c-1 journal](../journal/2026-11-03-stage5c1-sim-gain-tuning.md) |
| 0 | 2026-11-07, a tuned gain missing on one joint, in scratch copies: delete `p:` from only the right wheel's entry of `pitch_pid_controller` in the sim YAML; the same in the hardware YAML; delete velocity `i:` from only the right wheel in the sim YAML. The 12 breaks of the row above re-run on the current files | Each of the three: `FAIL ... \`p\` (SIM_TUNED_GAINS) is missing for right_add_feedforward_controller/right_wheel_joint`, exit 1 (the check before this change passed the first two, exit 0). The 12 older breaks: as before (11 red, control green). Real tree: six `ok`. [Review-fixes journal](../journal/2026-11-07-stage5c-review-fixes.md) |
| 0 | Make the tank description hold a `SimPlant` plugin (a comment containing it, in the tank `<ros2_control>` macro); rename `struct SimPlantParams` so the checker cannot read it | `verify_urdf.sh` `FAIL`, exit 1, with `got sim=1` in the `rocko_tank_mode sim=true` line; and `sim config check could not run (exit 2; this is not drift)` |
| 0 | (2026-11-26, `tools/check_plugin_names.py`) Three breaks, one at a time: rename the IMU's class in `rocko_env_hardware.xml`; change the motor plugin's exported base class in `Motor12VoltQuadEncoder.cpp`; misspell the motor plugin in the tank xacro | each `verify_urdf.sh` `FAIL`, exit 1, naming the plugin: `no <class name="rocko_env/ICM20948">`; `says base class ...ActuatorInterface, the source exports ...SystemInterface`; `no <class name="rocko_env/Motor12VoltQuadEncodr">`. After review, three more: the IMU's export commented out (`no PLUGINLIB_EXPORT_CLASS(rocko_env::ICM20948, ...)`); `SimPlant.cpp` commented out of `CMakeLists.txt` (`... exports it, but CMakeLists.txt does not build that file`); the XML's `<library path>` changed (`... but the CMake library target is rocko_env`). Restored: PASS |
| 0 | (2026-11-26, after the IMU plugin was renamed `BNO055`, finding L-2) Two breaks, one at a time: the xacro's `<plugin>` back to `rocko_env/ICM20948`; the plugin XML's `type` back to `rocko_env::ICM20948` | each `verify_urdf.sh` `FAIL`, exit 1: `no <class name="rocko_env/ICM20948">` (and `imu=0` in the real-hardware count); `says type rocko_env::ICM20948, but no PLUGINLIB_EXPORT_CLASS(rocko_env::ICM20948, ...)`. Restored: `PASS` ([journal](../journal/2026-11-26-rename-imu-plugin-bno055.md)) |
| 3 | Give `released_problem` (in `verify_sim.sh`) a hand-made launch log whose release stamp is 9.5 s, 2.5 s or -1.2 s (after) before the last sample in `metrics.json`; and a `metrics.json` with no `last_stamp_s` | 9.5 s: no problem. 2.5 s and -1.2 s: `less than 3 s before the probe's last sample`. No `last_stamp_s`: says so. Run on the function alone, not in a full `verify_sim.sh` run |
| host unit test of the plant | Weaken four of the `invalid_reason()` checks in a copy of `SimPlantModel.hpp` (allow `imu_delay_max_ms` up to 100000; drop the `battery_voltage_V`, `body_depth_m` and mass-matrix checks) | 5 of the #17 checks go red; the real header passes all 70 |

| 3 (H4) | Launch the check with the cutoff off (`tipover_pitch_deg` 0, which the controller logs as `TIPOVER CUTOFF DISABLED`) | `verify_sim.sh H4` went red: the commands written past the limit were -400 rad/s (548 of 548 non-zero) and no controller logged a trip. Restored: `PASS` |
| 3 (H4, 2026-11-07, the version that waits for the refusal) | In scratch workspaces in the container (the repo and its build untouched): (a) the cutoff off (`tipover_pitch_deg` default 0); (b) the re-arm band bypassed (`update()` given a re-arm limit of 1e9), so the re-arm at 60 deg is accepted. In scratch copies of `verify_sim.sh`: (c) all three re-arm messages sent to a topic nobody reads; (d) only the first one; (e) the re-arm delayed 12 s, and the same delay in the check as it was | (a) red: never tripped, 10943 of 10943 commands past the limit non-zero (-600 rad/s), and the publish found no subscriber; (b) red: `RE-ARMED` logged, no refusal, 3 non-zero commands (-900.8 rad/s) past the limit (after 2026-11-08 the sending stops at the first `RE-ARMED`: 1 non-zero command, one attempt); (c) red: neither controller refused any of 3 messages; (d) `PASS` on attempt 2; (e) the new check `PASS`, the old one `FAIL: the commands were not watched for 1 s after the refused re-arm`. The committed check: `PASS` 20 of 20 ([journal](../journal/2026-11-07-h4-verifier-fix.md)) |
| 3 (C3) | Launch with `command_timeout_s:=1000`, so the watchdog never fires | `verify_sim.sh C3` went red (the failure message was not recorded in this page). Restored: `PASS` |
| 3 (C3, 2026-11-03, send-time version) | In a scratch copy, launch with `command_timeout_s:=1000`; `:=0.03`; `:=0.5` | red each time: `never went True in the 2.0 s after the last command`; `went True only [0.0377, ...] s after a command, sooner than the 0.2 s timeout`; `the gamepad went silent for longer than 0.3 s ... and command_timed_out did not go True within [0.2, 0.3] s of it`. Restored: `PASS` 20 of 20 |
| 3 (C3, 2026-11-07, "handled" version) | Scratch copies of `verify_sim.sh` launching with `command_timeout_s:=1000`; `:=0.03`; `:=0.5` | red each time: `never went True in the 2.0 s after the last command`; `went True only [0.0405, 0.0397, ...] s after a command the node had processed`; `the gamepad went silent for longer than 0.3 s at [1.95] s ... (first True after the last command: 0.510 s)`. The committed check: `PASS` 20 of 20 |
| 3 (C3 node stall) | `DiffDriveController.py` frozen with `SIGSTOP` for 0.3 s, 1 s into the drive (no code change) | the previous check: `FAIL: ... went True only [0.0039] s after a command` (the second flake, reproduced); the new check: `PASS` |
| 3 (C3 stall) | In scratch copies, a 0.35 s `sleep` before the checker's 40th command | the old check: `FAIL: ... went True 0.001 s after the last command` (the flaky failure, reproduced); the new check: `PASS`, judging the time-out in the gap. Also injected at command 21 (0.35 s and 0.25 s): `PASS` |
| 3 (C2) | Make a failed IMU read export `0.0` instead of holding the last value | `verify_sim.sh C2` went red with 4 exported pitch samples of exactly `0.0`. Restored: `PASS` |
| 3 (H6) | Set the sim's `reference_and_state_interfaces` back to `["pitch"]` | `verify_sim.sh H6` went red (the D term then has no rate to read; the failure message was not recorded in this page). Restored: `PASS` |
| 3 (S2b) | The S2b scenario itself: U with the pitch loop's sign flipped (`pitch_sign:=1`) | U failed by the pitch diverging, 35 deg 0.194 s after release (limit 1.0 s): `SCENARIO S2b: ok` (2026-11-03) |
| 3 (S2b) | In a scratch copy of `verify_sim.sh`, S2b without the flip (`pitch_sign:=-1`) | `SCENARIO S2b: FAIL: U failed, but not by a fast fall within 1.0 s`: U's failure was the slow oscillation, so S2b refused it as the wrong reason; exit 1 |
| 3 (AB) | In a scratch copy, AB with `disable_torque:=true` | `SCENARIO AB: FAIL: fell 0.449 s after release, sooner than 3.0 s: not the slow run-away of H-12`; exit 1 |
| 3 (I) | In a scratch copy, I with the push size 0 | `SCENARIO I: FAIL ...: no push seen: the largest pitch_rate jump near 2.0 s was 0.0 deg/s (need >= 80)`; exit 1. (The real run saw a 98.7 deg/s jump: the first end-to-end run of SimPlant's impulse) |
| 3 (V) | In a scratch copy of `sim/scenario_checks.py`, the fake gamepad on a topic nobody reads | `SCENARIO V: FAIL ...: the mean measured velocity did not reach 0.09 m/s within 3.0 s of the step`; exit 1 |
| 3 (U) | In a scratch copy, U from exactly upright (`U_START_DEG=0.0`) | `SCENARIO U: PASS`, `SCENARIOS: PASS (exit 0)`: the pass branch and exit 0 work, and a start at exactly 0 would make U meaningless (why it starts at 2 deg). The pass branches of I and V have **not** been exercised |
| host unit test of the tipover latch | Two deliberate breaks to `TipoverLatch.hpp` (made when the test had 10 cases) | each went red on a named case (the two breaks are not listed here); the unbroken header passes with `all TipoverLatch tests passed` |
| host test of the watchdog | Four deliberate breaks to `DiffDriveController.py` / `Joystick.py` (made when the test had 13 checks; `Joystick.py` and its checks were removed 2026-11-26) | each went red (the four breaks are not listed here); the count of checks is in the host-test table |
| 0 | `tools/feedforward_timeout_test.cpp`: two deliberate breaks of `FeedforwardTimeout.hpp` (which two was not passed to the author of this page) | the test went red on both (2 of 2). Restored: passes 7 of 7 |
| 0 | `tools/feedforward_timeout_test.cpp` again, after it was changed to assert on `just_timed_out()` and the returned value (round 4 fixes, 2026-11-03), compiled against scratch copies of the header: (a) `just_timed_out_` true on every timed-out cycle (edge detection removed); (b) `update()` returns the stored value even when stale | red on both: (a) `!f.just_timed_out()` in `test_old_value_becomes_zero_and_logs_once`; (b) the `== 0.0` check one nanosecond past the limit in the same test. Real header untouched: 7 of 7 |
| 0 | `tools/imu_node_test.py`, run against a scratch copy of `ICM20948.py` with the +/-2000 deg/s check disabled (2026-11-03) | `test_out_of_range_rate_is_nan_and_logged` went red (`gyro 40.0 rad/s: the rate must be NaN`), 6 of 7. Real node: 7 of 7. (The node and this test were removed on 2026-11-24, finding C-1.) |
| 0 | `tools/imu_snapshot_check_test.cpp` against scratch copies of `ImuSnapshotCheck.hpp`, one break each (2026-11-24): offset not added; all-equal rule removed; rate limit removed; sign ignored; output written on a rejected sample; pitch-jump check always true; (review round 2) rate step unchecked; the new rate widening the pitch allowance; (round 4) the acceleration term removed from the pitch allowance | red on 9 of 9 (the last only after its test case was tightened: at first it stayed green). Restored: `all ImuSnapshotCheck tests passed` |
| 0 | `tools/zero_commands_test.cpp` against scratch copies of `ZeroCommands.hpp` (2026-11-24): stop at the first failed write; failures not counted | red on 2 of 2. Restored: `all ZeroCommands tests passed` |
| 0 | `tools/wheel_encoder_test.cpp` against scratch copies of `WheelEncoder.hpp`, one break each (2026-11-24): the +1 group of the table made -1; the ±2 case dropped; the speed divided by a fixed 0.01 s; the reference moved on a zero period; a NaN period added to the elapsed time | red on 5 of 5. Restored: `all WheelEncoder tests passed` |
| 0 | `tools/supervisor_state_machine_test.py` with the supervisor's disable rule set back to "only `active` is unconfirmed" (2026-11-24) | the new row 4.14 case went red. After review round 1 (immediate kill, and no rule while starting), each of the two rules broken in turn: red on both. Restored: 23 tests pass |
| 3 | Run check `FF` with the age limit infinite, and again with it set to 50 ms (`kMaxFeedforwardAgeNs` changed in a scratch build; `FF_AGE_S` left at 0.2) | red both times: with an infinite limit no time-out is ever logged after the kill; with 50 ms it is logged sooner than `FF_EARLIEST_S`. Restored: `PASS` |
| 3 (FF, 2026-11-03, timed from the last message sent) | The same two scratch builds (limit 1000 s; 50 ms) | red both times: `never logged 'Feedforward on ... ms old' after its last message`; `logged the time-out less than 0.2 s after the last message was sent` (0.057 s, 0.055 s). Restored: `PASS` 20 of 20 |
| 0 | In a scratch copy of the tree (`--root`), change `FF_AGE_S` in `verify_sim.sh` from 0.2 to 0.5 | `sim/check_sim_config.py` prints `FAIL  the feedforward age limit differs: kMaxFeedforwardAgeNs ... is 0.2 s, FF_AGE_S in verify_sim.sh is 0.5 s`, exit 1; the real tree was not touched and prints `ok` (2026-11-03) |
| (not shown to fail) | The later additions: the latch test's re-arm band cases, the watchdog test's 3 added checks, the heartbeat test's 5th, `imu_node_test.py` (including its new `read_pitch_rate` default test: not recorded), `H4`'s rule that both controllers refuse the one message, and `C3`'s rule that `resumed` comes before `timed out` | whether these were made to fail was not passed to the author of this page; treat them as unproven until it is |
**Also checked:** the real-hardware `<ros2_control>` elements (`use_mock_hardware:=false`) are
semantically identical to those at `HEAD` — 3 of 3 blocks in balancing mode, 2 of 2 in tank mode —
so the mock did not change what the robot loads.

## What the ladder has already caught

The first run of this ladder, while it was being built, found real defects. They are recorded here
because they show what each tier is for.

| Found by | Defect |
| --- | --- |
| Tier 2 (first launch) | `pid_controller` and `diff_drive_controller` were never declared in `package.xml`, so a fresh machine could not launch either mode |
| Tier 2 | The launch passed the URDF to `robot_state_publisher` as an unwrapped substitution, so any `: ` in an xacro comment made `launch_ros` fail with a YAML parse error |
| Tier 2 | Five Python executables were committed without the executable bit, so under `--symlink-install` they could not be run |
| Tier 1 (compiler warning) | `AddFeedforwardController` ignores the result of `set_value()` — finding **M-5** |
| Review of the hook | The guard hook failed *open*: a crash made the harness skip it. It now fails closed |
| Docs review, then a test | `build_ros.sh` could not fail: no `set -e`, ends in `echo`, so a failed build said `Done!` and exited 0. Tier 1 now exits 1 |
| Testing the fix | The container's `/ros2_ws/build_ros.sh` was a stale copy that no longer matched the edited host file (see the blind spots) |
| Asking whether the repo was ready for a new session | The container mounts one fixed folder, so a session in a git worktree would have run every tier against the main checkout's files and passed (see the blind spots) |

## Blind spots, stated plainly

- **The motor plugin is type-checked off-Pi, not built.** A change to `Motor12VoltQuadEncoder.cpp`
  gets Tier 0, the compile-only check (syntax and types, against hand-copied stub headers) and a
  reviewer's eyes, until it is built on a Pi. Tier 1 still leaves it out. The 2026-10-31 `write()`
  (findings H-2, M-1, M-3: always write the speed pin, a deadband, a clamp) is in exactly this state:
  compile-checked only, awaiting a robot.
- **Most of the controller stop logic still has no automated test.** The tipover latch (finding H-4)
  has a host unit test and the sim check H4, so its decision and its effect on the commands are
  checked, in the model. What stays unchecked is the rest of `AddFeedforwardController`: the
  NaN-to-zero rule, the 3-cycle hold, the refusal of non-finite commands and the `on_deactivate` stop
  (finding H-7). They are built by Tier 1 and loaded by Tier 2. Check C2 long deactivated the
  controller, so `on_deactivate` was called, but no check reads what it wrote (and the plant had
  already been deactivated by then). A gtest was declined in review round 2.
- **The IMU plugin and the encoder counting are not exercised.** The mock launch replaces the IMU and motor
  plugins (they need I²C and GPIO); the motor plugin, which counts its encoder itself since 2026-11-24
  ([how](encoders-in-cpp.md)), is not even built off the Pi (the compile-only check covers its syntax and types;
  `tools/wheel_encoder_test.cpp` its decoding and speed filter). `BNO055.cpp`, which since 2026-11-24 reads the BNO055 over I²C
  itself ([how the IMU is read](imu-i2c-read.md)), is compiled by Tier 1, but no tier runs it: not the I²C
  transaction, the start-up, the C-2 failure path or the 10 ms timeout. Its sample check has a host test
  (`tools/imu_snapshot_check_test.cpp`) and so do the counting rules of `ImuFaultTracker` (the
  [host unit test](#the-host-unit-test-of-the-imu-fault-tracker-not-a-tier)); how `read()` uses them is
  not run anywhere. `SimPlant` applies the same counting rule to its own simulated IMU (a copy of the
  decision, not `BNO055.cpp`), so it does not cover that file either. A sensor that freezes or resets
  while still returning valid-looking numbers is not detected by the code either (finding **H-9**).
  The BNO055 UART framing helper for C-1 (`Bno055UartProtocol.hpp`) has a host test but is used by no
  plugin, so nothing about the serial read it is meant for is tested
  ([proposal 0010](../proposals/0010-c1-imu-uart-and-encoders-in-cpp.md)).
- **Timing is not measured.** Container and mock timings say nothing about the Pi's 10 ms budget.
- **The simulator is a model with invented numbers.** Every physical parameter of `SimPlant`
  (masses, centre-of-mass height, inertia, motor constants, IMU delay, wheel radius) is an estimate,
  labelled `ESTIMATE, NOT MEASURED` in the code and in [sim-plant.md](sim-plant.md) §4. Nothing was
  measured on the robot, and no tier can check these numbers. The wheel radius has four disagreeing
  values in the repo (issue #16) and the sim picks none as right; its radius handling is tested only
  inside the header class, not through the plugin. A result from `verify_sim.sh` is about the model.
- **The sim holds the robot still until the controllers first command both wheels (the "release
  hold").** The hardware component activates seconds before the controllers are spawned, and a plant
  that fell in that gap would start every run already lying down. So `SimPlant` freezes the physics until
  both wheel commands are finite, and every sim time and scenario time counts from that moment. The
  robot has no such hold: its hardware is live as soon as it activates. This is a deliberate
  difference, and nothing has checked that it hides no problem; the release moment is only measured
  indirectly (the pitch starts to move about 0.06 s after it in the S1 command run).
- **The impulse parameters are not exercised end to end.** `impulse_time_s` and
  `impulse_angular_velocity_deg_per_s` are covered by the host unit test of the model, but no launch
  has run them and `verify_sim.sh` has no run that uses them. The recovery-from-an-impulse scenario does not
  exist. (The IMU-fault parameters `imu_fault_start_s` and `imu_fault_duration_s` are now run by check
  C2.)
- **The sim has one hardware owner; the robot has two.** `SimPlant` is one component that provides the
  wheels and the IMU. When its IMU rule trips and `read()` returns `ERROR`, the whole plant (wheels
  included) stops with it: check C2 long saw `controller_manager` deactivate `SimRocko` and all five
  controllers (see the paragraph under the proves table). On the robot the IMU and the motor plugin are
  separate components, and the motor plugin may keep driving its last command after the IMU fails
  (finding H-7). So this sim cannot show the H-7 behaviour, and a "safe" outcome after an injected IMU
  fault in the sim would not carry over.
- **The plant carries copies of robot code, which can drift, and only some are guarded.** The duty map
  in `SimPlantModel.hpp` is a copy of the new `Motor12VoltQuadEncoder::write()` (deadband, stiction
  offset, clamp), including its integer-division `MAX_RAD_PER_SEC` (119.38 rad/s, finding U-3 in
  [sim-plant.md](sim-plant.md), L-7 in the findings doc) on purpose; the encoder node's filtered velocity
  (speed over the real call period, filter weight 0.05) is a copy of the motor plugin's `WheelVelocityFilter` in `WheelEncoder.hpp`, which copied `QuadEncoders.py` (switch `model_encoder_node`). Guarded: a `static_assert` fails the
  build if `kWriteMaxRadPerSec` is "tidied" to 120 or more (it does not read the plugin, so a changed
  plugin constant still leaves the copy as it was), and `sim/check_sim_config.py` compares the IMU
  fault limits with `BNO055.hpp`. Not guarded: the `write()` duty map (the deadband, the stiction
  offset, the clamp) and the encoder-node copy (its filter constant and assumed period). Nothing
  checks that those still match the files they copy.
- **`rocko_sim_controllers.yaml` is a copy of the hardware controller wiring, and its gains may
  differ on purpose.** `sim/check_sim_config.py`, run by `verify_urdf.sh`, fails if the wiring
  (controller names, types, `dof_names`, interfaces, `update_rate`) or any `gains` entry differs from
  `rocko_controllers.yaml`, or if a controller's `gains` keys are not its `dof_names`. The only gains
  allowed to differ are the ones listed in its `SIM_TUNED_GAINS` (since 2026-11-03, stage 5c-1: before
  that every gain number and clamp could differ unchecked); each entry pins the hardware value, so a
  change to that gain in the hardware file fails too, and each must be present for every joint in
  `dof_names` in both files (since 2026-11-07). It cannot say whether the sim gains are sensible;
  only the scenarios can, and only about the model.
- **All the hardware plugins, `SimPlant` included, override `on_init(const HardwareInfo &)`, which the
  stage 3 author reports as deprecated in `ros2_control`.** The Tier 1 build prints no compiler warning
  for it, and this page's author did not check the installed headers, so whether a later release
  removes it is unknown. Not changed.
- **`/ros2_ws/build_ros.sh` can be a stale copy.** `docker/compose.yml` mounts that one file by itself;
  a file mounted alone is pinned when the container starts, so replacing it on the host while the
  container runs leaves the container with an older version. Run `src/ROCKO-env/build_ros.sh`, which
  is always current. Not fixed in `compose.yml`.
- **The container serves one checkout at a time.** `docker/compose.yml` mounts `..` (the checkout
  holding that compose file) under a fixed container name, and every checkout's compose file is in a
  folder called `docker`, so compose treats them all as one project. A git worktree or a second clone
  is therefore verified against whichever checkout last ran `up -d`, and passes. `up -d` is itself the
  switch, and it takes the container away from a session in another checkout. A container per checkout
  (a project name per checkout and no fixed `container_name`) would remove the problem; `compose.yml`
  is not changed.
- **`check_container_mount.sh` closes only part of that.** It says whether the container sees your
  files. It does not say the build output is yours (measured: it is not recompiled when the files are
  older), so rebuild from clean after a switch. A recreated container also loses the ROS packages
  `build_ros.sh` installed, so that rebuild needs the network. Nothing makes anyone run the script,
  though it has been on the allow-list since 2026-10-30
  ([proposal 0001](../proposals/0001-allow-container-mount-check.md)). Only Docker Desktop
  for macOS was tried: Linux and WSL2 were not.
- **No tier can test a permission rule.** Whether a `Bash(...)` string in `settings.json` matches
  the command an agent types, and whether the guard hook still denies and asks under each permission
  mode, can only be seen in a live session, by a person (the session transcript's per-call
  `permissionDecision` records then say why each call was accepted or refused). The check is
  [proposal 0002](../proposals/0002-unattended-run-settings.md)'s *Test for a human*, and it must be
  run outside `auto` mode, where a classifier can approve a call whose rule does not match. The
  project default is `acceptEdits` since 2026-10-30 and nothing has been run in it yet. The git
  hooks in `.githooks/` are tested on a throwaway repository and are inactive in this one until that
  proposal's item E is done.
- **`sim/check_sim_config.py` has known gaps** (stage 3 review round 3, each shown on a copy, none fixed
  because the review cap was reached): a duplicated `<xacro:arg>` (xacro keeps the first, the checker
  the last); an override typed into `rocko_sim.launch.py` (`body_mass_kg:=3.0` in the xacro command, or
  an extra parameter dict on the control node); a struct member in `SimPlantParams` not written as
  `type name = value;`; a second or oddly spaced `<param>` tag; a Python crash mislabelled as drift; and
  nothing checks that each entry of `read_parameters()` in `SimPlant.cpp` points at the member of the
  same name. A wrong value there changes the simulated robot without a red line.
- **The impulse has not been run end to end.** The IMU-fault branch (C-2) now has: check C2 runs a
  short and a long outage through a launch.
- **The stage 4 safeguards are checked in the model, not on the Pi, and each blind spot below is
  specific.**
  - *H4 (tipover cutoff).* It watches the commands `controller_manager` publishes on its introspection
    topic (best-effort QoS, so a dropped message is possible; 801 commands were seen in the latest
    run), not the PWM. The 35 deg limit is a proposal and applies to the **reported** pitch, which
    includes the xacro's `pitch_offset_deg` (since 2026-12-24 it makes the balance point read 0). A latched cutoff does not deactivate
    anything, so the upstream PID integrators keep winding while it is disarmed; the first command after a
    re-arm could be large (finding H-10), and the sim does not test a re-arm that is accepted, nor the
    10 to 35 deg re-arm band (the host latch test does). Activating a controller re-arms it without the
    band check. A frozen IMU that keeps a safe-looking pitch cannot trip it (H-9), and neither can a stopped
    IMU node, because the blocking `read()` (C-1) then never returns. `AddFeedforwardController.cpp` holds
    the tipover block twice, an inline block that runs and an unused duplicate helper, because the guard
    hook denied the move (next-steps row 1.14); nothing here checks that the duplicate matches. The three
    tipover keys are only code defaults in a file the hook does not watch. **H4 was flaky on its own
    timing (seen 2026-11-07, 2 of 4 runs red), fixed the same day:** the cutoff part passed every time;
    the check failed because it recorded a fixed 16 s from the first write while the re-arm, sent after
    the shell's `ros2 control` wiring check, was refused anywhere from 3.7 to 19 s after it. It now
    records until a sample is stamped 1 s after the later refusal. A second harness fault turned up while
    checking the fix: once in 30 runs the one re-arm message was lost (the publisher exited 0, neither
    controller logged anything); a message not refused by both is now sent again, up to 3 times, each
    attempt judged alone, so a lost message costs 5 s instead of a red run. Why the message was lost is
    not shown (likely DDS discovery that the publisher had finished and a subscriber had not).
    After the fix: 20 of 20 green (none needed a second message), red on the cutoff off and on an
    accepted re-arm ([journal](../journal/2026-11-07-h4-verifier-fix.md)). The 5 s reply wait is
    still wall time after the publish returned (refusals were stamped 0.24 to 0.27 s before it
    returned). Still not tested in the
    sim: an accepted re-arm and the re-arm band (above).
  - *C3 (watchdog).* The fake gamepad publishes `TwistStamped` straight to
    `/diffbot_base_controller/cmd_vel`, so the gamepad side (joy's `game_controller_node` and `BalanceTeleop.py`) is
    covered only by host tests with stand-ins, not by a launch. The timeout (0.2
    s) is a proposal. The reference steps to zero with no ramp (commands are ramped since 2026-11-16,
    finding H-13; the watchdog's zero is not); in the sim a trip in the middle of a 0.5 m/s drive leaned the
    model 16 to 20 deg ([journal](../journal/2026-11-16-teleop-dashboard-logging.md), [proposal 0012](../proposals/0012-command-ramp-and-watchdog-step.md)).
  - *H6 (pitch rate).* The sim's rate has no delay and an assumed sign (`pitch_sign`), so the check shows
    the wiring (the D term reads the exported rate) and not that the benefit exists. The real YAML has the
    same wiring since 2026-11-24 ([proposal 0016](../proposals/0016-pitch-d-term-from-the-gyro.md), applied on the Pi 2026-11-24; its stand test
    has not been run); the gyro axis and sign (`pitch_rate_axis`, `pitch_rate_sign`, hardware parameters in
    `rocko.ros2_control.xacro` since 2026-11-24) were measured on the robot on 2026-11-23 (axis 0, sign -1, unit correct:
    [journal](../journal/2026-11-23-gyro-check.md)). Since 2026-11-24 the plugin reads gyro and angles in one burst
    and judges them together, like the sim's fault policy: a bad rate is a failed read. Upstream
    `pid_controller` sets the rate **reference** once, at activation (finding L-8), which the sim hides
    because its robot is still then (rate 0.0); on the robot the supervisor enables balance only while the rate is
    small. The wiring check now allows no difference between the two files.
  - *C2 (IMU outage).* See the paragraph under the proves table: it is one component in the sim.
- **No tier here covers the Pi build.** The last one passed, from clean, on 2026-12-24 at `1dd1919`
  ([journal](../journal/2026-12-24-robot-ready-for-the-stand-test.md)). Nothing here compiles the motor plugin against real WiringPi (the
  compile-only check uses stubs) or checks that the `OFF` path produces a working `librocko_env.so`.
- **Dependency versions are not pinned.** `rosdep` installs the current Jazzy release of
  `pid_controller` and `diff_drive_controller` (4.42.1 in the container on 2026-10-27, `pid_controller` 4.43.1 on 2026-12-24). ADR 0001 pins
  `ros2_control` ≥ 4.0.0, not these. Check what a fresh Pi actually gets.
- **A skip build cannot run the real motors.** Launched with the mock off it prints
  `Could not create class of type rocko_env::Motor12VoltQuadEncoder` and the controllers never come
  up. That is the plugin being absent; it fails safe.
- **Launch files can sidestep the gain guard** by loading a different YAML; the
  `ros2-control-reviewer` agent checks for it, nothing automated does.
- **The gain guard reads lines, not YAML.** It cannot see a quoted key (`{"p": 5}`), a `gains: |` block
  scalar, or an edit that moves a line out of its map. Closing that needs a YAML parser (PyYAML),
  which the host may not have; see the hook's docstring.
- **Nothing opens the Foxglove layouts in Foxglove.** `verify_tools.sh` checks that the bridge listens and that
  every signal the layouts name exists, not that Foxglove accepts the files.
- **No tier opens RViz.** The RViz layouts are installed now (finding **L-4**; after a build,
  `install/rocko_env/share/rocko_env/rviz/` holds `rocko.rviz` and `rocko_view.rviz`), but that RViz
  starts with them needs a display, and `view_robot.launch.py` has not been run since its default
  argument changed.
- **Nothing here covers x86_64.**

## Keeping this page true

Change this page in the **same commit** as anything that changes a tier: a new check, a tier built, a
blind spot closed or opened. If a status here disagrees with what a command prints, the command is
right and this page is a bug.
