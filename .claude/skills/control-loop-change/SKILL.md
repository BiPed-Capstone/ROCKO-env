---
name: control-loop-change
description: Procedure and real-time rules for changing anything in ROCKO's 100 Hz control path — hardware plugins (Motor12VoltQuadEncoder with its WheelEncoder, BNO055), controllers (AddFeedforwardController), update_rate, or the interface wiring in rocko_controllers.yaml. Use before editing any of those, and when asked about loop latency, jitter, blocking calls, real-time safety, or why the balance loop is unreliable.
---

# Changing the 100 Hz control path

This is the most consequential code in the repo and the easiest to break invisibly. You may change
it without asking anyone — **but only through this procedure**, because nothing you can run here
observes the robot balancing.

## 1. Self-check before the first edit

Write these four answers into the run journal ([`docs/journal/`](../../../docs/journal/README.md)).
They are not a gate; they are what makes the change reviewable and explainable afterwards.

1. **Which cycle stage** you touch — `read()`, `update()`, or `write()` — and what else runs in that
   same 10 ms.
2. **The concept, in your own words, for this change.** Why does it matter to a balancing robot? Loop
   delay eats phase margin: an inverted pendulum with a 20 ms feedback delay is a genuinely harder
   plant than the same robot at 2 ms, and no gain set recovers the difference. A student will read
   this paragraph; write it for them.
3. **A measurement or an admission.** The number that justifies the change and the tier it came from,
   or a plain statement that you are reasoning without one. Timings from the container or the mock
   say nothing about the Pi's scheduler — never cite them as latency evidence.
4. **Is it gated?** A change to a gain, `update_rate`, a version pin, or that removes or weakens a
   safety behavior is not yours to make: write a proposal ([`docs/proposals/`](../../../docs/proposals/README.md))
   and continue with everything else. The hook asks a human about a gain or `update_rate` and denies the rest; make a gain edit only
   when a human has already agreed to those values.

Then implement. Do not wait.

## 2. The budget

`update_rate: 100` in `rocko_env/rocko_env/bringup/config/rocko_controllers.yaml` means **10 ms**
for the whole chain, on Pi-class hardware, with Linux's default scheduler. Every hardware plugin's
`read()`, every controller's `update()`, and every `write()` shares that window.

## 3. Hard rules inside read/update/write

Never, in the loop:

- **Block.** No service calls, no `spin_until_future_complete`, no futures, no sleeps, no unbounded
  waits. Device I/O goes *inside* the hardware plugin, in C++, in-process. A Python node reached over
  DDS is not a driver — that round trip is unbounded and jittery by construction.
- **Allocate.** No `new`/`malloc`, no container growth, no `std::string` building, no `std::function`
  that captures by value. Size everything in `on_init`/`on_configure` and reuse it.
- **Log unconditionally.** `RCLCPP_INFO` takes a lock and can hit a syscall. Use
  `RCLCPP_INFO_THROTTLE`, or push telemetry through `realtime_tools::RealtimePublisher`.
- **Touch the filesystem**, or take a mutex that a non-RT thread also holds. Cross the boundary with
  `realtime_tools::RealtimeBuffer` (single producer, single consumer) or `RealtimeBox`.
- **Fail into a safe-looking value.** A failed IMU read reported as pitch = 0.0 tells the controller
  the robot is perfectly upright at the exact moment it has no idea where it is. Return
  `hardware_interface::return_type::ERROR`, or hold the last sample *and* set a fault flag something
  acts on. Never invent data. The same goes for ignoring a return value: a dropped
  `set_value()` is a command that silently did not happen.

## 4. Rules specific to this robot

- **One IMU transaction per cycle.** Reading roll, pitch, and yaw as three separate I²C
  transactions produces an attitude from three different instants — an orientation the robot was
  never in. Read once, use that snapshot.
- **Derivative comes from the gyro**, not from differentiating fused pitch. The fusion filter adds
  delay, and differentiating a delayed signal gives a D term that fights you.
- **Clamp at the hardware boundary.** Every value written to PWM is range-checked in `write()`, not
  trusted from upstream.
- **Software PWM period must be well above the control period.** Equal periods (both 100 Hz today)
  alias, and one lost write latches the previous duty cycle.
- **Near-zero is still a command.** Skipping the write for small values leaves the last PWM latched
  on the motor. Write it.
- **Determinism beats average speed.** A bounded 3 ms is better than a usually-0.5 ms that sometimes
  takes 30. Optimize the worst case.

## 5. Files in the critical path

- `rocko_env/rocko_env/hardware/motors/Motor12VoltQuadEncoder.cpp`, `include/rocko_env/wheel.hpp`,
  `include/rocko_env/WheelEncoder.hpp` (the encoder counting and speed filter, read every cycle)
- `rocko_env/rocko_env/hardware/sensors/bno055/BNO055.cpp` and the headers it includes (`ImuFaultTracker.hpp`,
  `ImuSnapshotCheck.hpp`, `Bno055UartProtocol.hpp`)
- `rocko_env/rocko_env/controllers/add_feedforward/AddFeedforwardController.cpp` and its headers (`TipoverLatch.hpp`,
  `FeedforwardTimeout.hpp`, `ZeroCommands.hpp`)
- `rocko_env/rocko_env/bringup/config/rocko_controllers.yaml`

**`Motor12VoltQuadEncoder.cpp` is not compiled in the container.** It needs WiringPi, so the
off-Pi build leaves it out (`-DROCKO_SKIP_WIRINGPI=ON`). A green Tier 1 build says nothing about an
edit to that file. Read it twice, have `realtime-auditor` read it, and write in the journal that it
is uncompiled and needs a Pi build. Do not let a green build imply otherwise.

## 6. After implementing

Run the loop from [CLAUDE.md](../../../CLAUDE.md): verify up the ladder (see `build-verify`), then
review in parallel — **`realtime-auditor` is mandatory here**, plus `ros2-control-reviewer` and
`explainability-reviewer`. Fix every confirmed finding and go round again. Cap at three rounds; if
round three is still dirty, stop and hand the remaining findings to the human.

Finish with the hardware procedure: what a person should do, tethered, to see whether the robot
actually behaves — what to launch, what success looks like, when to abort.

## 7. Known findings — read before proposing anything

[`docs/claude-analysis/balance-loop-findings.md`](../../../docs/claude-analysis/balance-loop-findings.md)
catalogues the problems found in the loop (blocking service calls, IMU failure reporting upright, open-loop
motor command, no tipover cutoff, no watchdog) with severities, locations and a status line for each; several
are fixed in code (C-1, C-2, C-3, H-4, H-6), so read the status before assuming one is live.
[`bno055-improvements.md`](../../../docs/claude-analysis/bno055-improvements.md) covers the sensor side.

Check whether your idea is already written up there. If it is, reference the finding ID (C-1, H-3, …)
instead of rediscovering it, and **respect the stated ordering**. (C-1 dominated the sensor work until it was
fixed on 2026-11-24; [`docs/next-steps.md`](../../../docs/next-steps.md) has the order as it stands.)

Note what the findings do and do not tell you to do. Fixing C-1 (move device I/O into C++) or C-2
(stop reporting upright on failure) is code you may write — and a *reduction* of the fail-safe
behavior never is. Adding a tipover cutoff (H-4) or a watchdog (C-3) *adds* a safeguard, which is
always allowed; choosing its threshold is a hardware decision, so make it a named parameter and put
the proposed value in a proposal.
