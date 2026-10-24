## Context

`firmware/` runs a cascaded dual-encoder servo on an STM32H503KBU6: `motor.loopFOC()` in the superloop, a 500 Hz outer position/velocity loop, and SimpleFOC voltage-torque control driving a DRV8311H in 3x PWM mode at 25 kHz. The 1104 motor (7 pole pairs — measured 2π/0.8904 = 7.06, not the 6 recorded in `AGENTS.md` and the superseded change) turns through a 21.1538:1 gearbox whose kinematics invert sign, so `ω_rotor = −21.1538·ω_out`.

Three measured facts constrain this change:

1. **Flash is nearly exhausted.** Before this change the `miniata_uart` build was 56,832 B against Katapult's 57,344 B single-bank ceiling — 512 B free. Retiring `[DIAG]` and adding the loop-rate field lands at 56,344 B (1,000 B free). `sweep.cpp` and `main.cpp` already compile out under `MINIATA_MOTOR_APP`, so the only reclaimable code in the motor image is the 1 Hz `[DIAG]` register dump in `motor_app.cpp`.
2. **Two different hardware walls sit at the same speed range.** Back-EMF is *not* the binding constraint on 5 V: at 100 rad/s output (2,115 rad/s rotor) the motor needs 4.70 V of BEMF, reachable inside a 5.0 V rail. Commutation is the constraint: 7 pole pairs at 100 rad/s output implies 2,356 Hz electrical, i.e. 10.6 PWM periods per electrical cycle at 25 kHz and a required sensor-sampled FOC rate of ≥23 kHz. The superloop rate is unknown and unmeasured today.
3. **The host runner cannot resolve the answer** because it samples at 20 Hz while holding 150 ms per step.

Hardware decisions already taken with the operator: external 5 V battery (not USB 1 A), torque stage run as specified including the steps that sit at the OCP rail, and 100+ rad/s retained as a stretch target rather than a requirement.

## Goals / Non-Goals

**Goals:**
- Make the superloop rate observable from the host without growing flash, so the velocity ceiling can be attributed to either back-EMF or commutation sampling.
- Replace the stale characterization runner with one that produces statistically usable data at 20 Hz telemetry, keeps the stationary voltage envelope safe on battery, and always disarms.
- Record the empirical velocity ceiling, and express it with the rotor velocity / electrical frequency / loop rate triple that explains it.
- Remove the documentation contradictions that would otherwise cause the next agent to re-derive 6 pole pairs and a 200 mA envelope.

**Non-Goals:**
- Sensor angle interpolation/extrapolation or open-loop angle advance between FOC steps. These are the levers that would raise a commutation-limited ceiling toward the 100+ rad/s stretch goal, but they are firmware features that do not fit in 512 B and need their own change once the ceiling number exists.
- Current sensing or DRV8311 fault readback; the torque stage diagnoses chopping from kinematics, not from a fault line.
- Any change to Sector 0 Katapult, the Flash config layout in Sector 15, the control-table register map, or the I2C transport.

## Decisions

### 1. Loop rate from a superloop counter, not DWT or a hardware timer

Increment a `uint32_t` in `loop()` and, inside the existing 20 Hz telemetry emission, divide the delta by the elapsed milliseconds. Publish as a new trailing `lhz:` field.

Alternatives considered:
- **DWT->CYCCNT delta**: more precise, but needs enable/overflow handling and buys nothing here — the counter's purpose is order-of-magnitude attribution (is the loop 4 kHz or 20 kHz?), not a cycle-accurate profile.
- **A hardware timer counting loop passes**: costs a timer and ISR, and would measure a different suspension point than the one that matters.
- **Extending `ControlTableData`**: changes the packed register map and therefore the I2C contract; rejected.

The counter is intentionally included in the measurement — telemetry TX happens inside the loop whose rate is reported, which is the honest denominator for "how often does FOC get a new sensor sample".

### 2. Retire `[DIAG]` to fund the field

The 11-field TIM1/GPIO/limit dump exists to prove PWM bring-up, which is done and persisted in Sector 15 (`zero_ang`, `dir`). Deleting it is both the flash budget for the counter and the removal of a periodic 250 kbaud burst from the loop being measured. Build size is re-checked against 57,344 B as an acceptance criterion; if the net change is positive, the DIAG removal is also the last free lever and any further feature needs its own budget discussion.

### 3. Rotor velocity from encoder-angle differencing at the outer tick

Report `present_mot_vel` as `(motEnc.getAngle() − prev) / dt` over the 500 Hz outer tick using the full-turn angle, rather than `motor.shaft_velocity`.

Alternatives considered:
- **`motor.shaft_velocity`**: shaped by the velocity LPF configured for the PID (`LPF_velocity.Tf = 0.005`), so a characterization run would report lag as deceleration near saturation.
- **`motEnc.getVelocity()`**: also filtered by the sensor LPF, and its filter state is shared with the control path — the same objection.
- **Mechanical-angle differencing**: rejected outright; at 1,269 rad/s rotor the angle advances ~2.5 rad per 2 ms tick, which is unresolvable by ±π unwrapping. The full-turn getter is wrap-safe.

### 4. Host runner owns the safety envelope

The `lim_volt` ceiling is computed and applied before every velocity setpoint, from `min(5.0, 1.0 + 21.1538461·|v|/450)`, and the loop clamps the ceiling at 5.0 V — which the formula exhausts at 85 rad/s output. Dwell becomes ≥1.0 s per step so the 20 Hz stream yields ≥20 samples, with the steady-state window taken from the last 30% of the dwell.

Telemetry parsing moves from the `plotter` CSV line to the key:value line, because the ramp needs `arm` and `lhz` in the same record as `vel` and `mot`; CSV mode carries four floats and no state.

### 5. Torque stage doubles as the go/no-go gate

Run as specified: `lim_volt 4.5`, then `t 0.5 … t 4.0` in 0.5 V steps, `--torque-dwell` 1.2 s, 0.2 s gap. Steps whose measured travel is zero are reported as stall/chopped rather than as delivered torque, and the per-step current estimate uses `(|V_cmd| − |BEMF|)/R_winding` so the numbers do not claim 8 A while the driver is chopping at its 3.2 A comparator.

The 1.2 s/0.2 s duty is what keeps the stator thermally survivable at the OCP rail; the runner must not lengthen it. No `save` is issued after `lim_volt`, so the 4.5 V ceiling does not persist into later boots.

### 6. Disarm on every exit path, and persist the result

`try/except/finally` with `v 0.0`, `t 0.0`, `disarm` in the `finally` block, then a bounded read loop that confirms an `arm:0` record; a failed confirmation is reported as a run failure, not merely logged.

The JSON summary is written by default (timestamped filename) with `--no-report` as the escape hatch, because the ceiling is this change's only deliverable and an opt-in flag would leave it in scrollback.

### 7. Assert motion direction at every stage

Output velocity must share the sign of the commanded torque or velocity; a mismatch aborts the run with an explicit "kinematic sign is inverted" message, and tracking error is reported signed.

This is not defensive padding. Magnitudes are all the ceiling and saturation tests consume, so a regression of `target_mot_vel = -MINIATA_GEAR_RATIO * v_cmd` — the single most expensive bug in this project's history — would report **100% tracking and a clean ceiling with the horn running backwards**. The torque stage gets the same assertion, since its only pass criterion is otherwise "it moved".

## Risks / Trade-offs

- **`[DIAG]` is the only in-band view of TIM1 registers** → once removed, PWM-register forensics require a rebuild. Accepted: PWM bring-up is signed off, and the register dump can come back on the next build if a DRV fault ever needs it.
- **The runner's parser is coupled to the firmware's telemetry format** → a field rename silently yields `None`. Mitigated by failing the stage loudly on a missing field instead of substituting a default.
- **Battery sag during the ramp corrupts the ceiling, and cannot be measured** → `present_vbus` is a constant `5.0f` on this board (no VBUS sense populated), so sag cannot be separated from load torque. Rather than pretending otherwise, the report labels a below-rail, well-sampled stop as `torque/load` *and* attaches a caveat that supply sag is not excluded. Measuring it properly is a separate change (ADC channel on the rail).
- **Torque at 4.0 V heats a small stator** → operator hand-check between stages; the runner refuses to run the velocity ramp if the torque stage did not complete, so a heat-soaked run is not silently attributed to commutation limits.
- **Position stage zeroes the reference while armed** → `zero` runs before any `p`/`q` command and target position is re-issued afterwards, so the reference change cannot cause a step command into the gearbox.
