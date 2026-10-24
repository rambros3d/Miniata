## 1. Firmware Instrumentation

- [x] 1.1 Remove the 1 Hz `[DIAG]` TIM1/GPIO/limit register dump from `motor_app.cpp` and re-measure the `miniata_uart` binary size.
- [x] 1.2 Add a superloop iteration counter and publish the observed loop rate as a trailing `lhz:` field in the 20 Hz telemetry line.
- [x] 1.3 Report `present_mot_vel` from full-turn motor-encoder angle differencing over the 500 Hz outer tick instead of `motor.shaft_velocity`. Published as `mvel:` in the telemetry line.
- [x] 1.4 Delete the dead `lim_curr` command (its write to `motor.PID_velocity.limit` is overwritten by the outer loop every 2 ms) and update the `help` line accordingly. (`lim_curr` was never listed in `help`; nothing to remove there.)
- [x] 1.5 Build `miniata_uart` and confirm `firmware.bin` stays below the 57,344-byte Katapult ceiling.
  - Measured: **56,344 bytes** (was 56,832 before this change) — 1,000 bytes of headroom. RAM 2,868/32,768 B.

## 2. Characterization Runner

- [x] 2.1 Rewrite `firmware/scripts/characterize_closed_loop.py` to parse key:value telemetry (including `arm` and `lhz`) and to fail loudly on missing fields.
- [x] 2.2 Implement the dynamic voltage ceiling `min(5.0, 1.0 + 21.1538461·|v|/450)` applied before each velocity setpoint, with `--dwell` defaulting to 1.0 s and steady-state statistics taken from the last 30% of each dwell.
- [x] 2.3 Implement Stage 1 torque sweep (0.5–4.0 V at a 4.5 V ceiling, 1.2 s dwell / 0.2 s gap) reporting measured travel, delivered velocity, and a BEMF-corrected current estimate, flagging zero-travel steps as stall/chopped.
- [x] 2.4 Implement Stage 2 velocity ramp with saturation detection, reporting peak sustained output velocity, rotor velocity, electrical frequency at 7 pole pairs, and the loop rate at the final step.
- [x] 2.5 Implement Stage 3 position verification (direct `p` steps and trapezoidal `q` moves) reporting settled position, residual error, and peak velocity versus `vmax`.
- [x] 2.6 Implement guaranteed disarm (`v 0.0`, `t 0.0`, `disarm`) with a bounded `arm:0` confirmation in `finally`, and a `--report` JSON summary writer. The summary is now written by default to a timestamped file, with `--no-report` to suppress it.
- [x] 2.7 Assert commanded-vs-measured motion direction in the torque and velocity stages, abort with an explicit kinematic-sign error when they disagree, and report tracking error signed rather than absolute.
- [x] 2.8 Separate the torque dwell (`--torque-dwell`, 1.2 s) from the velocity dwell, so the stage matches the duty cycle the stator's thermal argument assumes.

## 3. Runner Verification Without Hardware

- [x] 3.1 Build a pty-based fake firmware that emits the real telemetry format and honours `lim_volt`, `v`, `t`, `p`, `q`, `arm`, `disarm`: `firmware/scripts/fake_miniata_pty.py`.
- [x] 3.2 Run the full three-stage suite against the fake device and confirm ceiling gating, sample counts per step, saturation detection, report generation, and `arm:0` verification.
  - `python3 fake_miniata_pty.py --self-test` passes: stall step flagged, ≥15 samples per step, every `v` preceded by its own `lim_volt`, `arm:0` confirmed, 12 rad/s ceiling discovered at a 6 kHz loop and correctly classified as torque/load-limited, and the same plant at a 1.5 kHz loop classified as commutation-limited.
- [x] 3.3 Add an inverted-plant mode to the fake and confirm the runner aborts with the kinematic-sign error instead of reporting a ceiling, while still disarming.
  - Verified: inverted plant exits non-zero with "kinematic sign is inverted" and `arm:0` still confirmed.

## 4. Hardware Characterization (requires board on external 5 V battery)

Not executable in the implementation session: no board attached, and the flash step needs Katapult over `/dev/ttyACM0`. Everything the run depends on is now built and verified on the host side.

- [ ] 4.1 Flash the instrumented firmware via Katapult UART and confirm `lhz:` appears in telemetry with a plausible rate.
- [ ] 4.2 Run Stage 1 torque sweep; hand-check stator temperature before continuing.
- [ ] 4.3 Run Stage 2 velocity ramp and record the empirical ceiling with its rotor velocity, electrical frequency, and loop rate.
- [ ] 4.4 Run Stage 3 position verification for direct and trapezoidal modes.
- [ ] 4.5 Record the measured ceiling and limiting mechanism in the performance summary and in `handover.md`.

## 5. Documentation Reconciliation

- [x] 5.1 Correct pole pairs to 7 in `AGENTS.md` and record the measured `2π/0.8904` derivation.
- [x] 5.2 Split the voltage envelope in `AGENTS.md` by power source (USB 1 A: ≤0.4 V stationary; battery: ≤0.8–1.0 V stationary) and state which regime the characterization ran in.
- [x] 5.3 Mark `test-closed-loop-modes-max-vel` as superseded by this change, then archive it as `2026-10-24-test-closed-loop-modes-max-vel` with `--skip-specs` so its 6-pole-pair / 100+ rad/s / 4 V-stationary-torque requirements never merge into the main specs.
- [x] 5.4 Record that the encoder ship point (Mode 1 @ 15.6 MHz) is still unvalidated in `handover.md`, and rewrite its §6 action plan to point at the runner that exists rather than a script still to be written.
