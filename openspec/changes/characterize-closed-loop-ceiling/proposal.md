## Why

The dual-encoder servo now runs in all four control modes, but nobody knows what its actual velocity ceiling is, and the documentation asserts two numbers that the hardware cannot reach: a 100+ rad/s output target (94% of the motor's 5 V no-load speed) and a 6-pole-pair motor (measured 2π/0.8904 = 7.06). The remaining work on `test-closed-loop-modes-max-vel` is written against those stale assumptions, and its runner cannot produce usable data: 150 ms holds against 20 Hz telemetry yield three samples per step, and its torque stage measures the already-known OCP rail rather than actuator behaviour. Characterizing the ceiling requires one measurement the firmware does not yet expose — the superloop rate that bounds electrical commutation frequency — and there is only 512 bytes of flash free to spend on it.

## What Changes

- **Retire the bring-up `[DIAG]` print, add a loop-rate telemetry field**: replace the 1 Hz, 11-field register dump in `motor_app.cpp` with a `loop_hz` value (measured superloop iterations per second) published in the `pos:/vel:/iq:/mot:/arm:` telemetry line. This both frees flash (the build sits 512 B below Katapult's 57,344 B limit) and removes a periodic 250 kbaud burst from the loop being measured.
- **Derive rotor speed from the motor encoder**: publish `present_mot_vel` from the shared `motEnc` rather than relying on SimpleFOC's internal filtered `shaft_velocity` for reporting, so the ceiling measurement is not distorted by the velocity LPF used by the PID.
- **Rewrite the host runner `firmware/scripts/characterize_closed_loop.py`**: battery-safe dynamic voltage ceiling (`min(5.0, 1.0 + 21.1538·|v_out|/450)`), 1.0 s dwell per velocity step and 1.2 s for torque, signed direction assertions on every stage (a reversed kinematic sign must abort, not report a healthy ceiling), `arm:0` verification with guaranteed disarm, 7 pole pairs, BEMF-aware current estimate, abort-on-`err:` handling, a JSON summary written by default, and a recorded ceiling with the loop-rate context that explains it.
- **Run the three stages on the external 5 V battery**: torque sweep as specified (0.5–4.0 V, gates "does it spin at all"), velocity ramp to saturation, then direct and trapezoidal position.
- **Reconcile the documentation with measurement**: pole pairs 7 everywhere, voltage envelope labelled by power source (USB 1 A vs battery), the dead `lim_curr` command removed, and the velocity requirement restated as empirical ceiling discovery with 100+ rad/s retained as a stretch target.
- **Supersede `test-closed-loop-modes-max-vel`**, whose tasks are both unchecked and already satisfied by committed-in-working-tree code.

## Capabilities

### New Capabilities
- `closed-loop-ceiling-characterization`: measurement of the actuator's achievable output velocity, its limiting mechanism (back-EMF vs commutation sampling), and the loop-rate instrumentation that distinguishes them.

### Modified Capabilities
<!-- None: the affected main specs are bootloader and open-loop bring-up; closed-loop servo behaviour has no main spec yet. -->

## Impact

- `firmware/src/motor_app.cpp`: retire `[DIAG]`, publish loop rate, refine motor velocity telemetry.
- `firmware/src/comm_uart.cpp`: telemetry line field, remove dead `lim_curr`, `help` text.
- `firmware/scripts/characterize_closed_loop.py`: rewritten characterization runner.
- `AGENTS.md`: it carried both stale claims, so pole pairs are corrected to 7 (with the measured derivation) and the voltage envelope is split by power source.
- `handover.md`: its pole-pair and battery-envelope statements were already correct. It needed the unvalidated-encoder-ship-point caveat and a §6 action plan that points at the runner that exists instead of one to be written.
- Flash budget: the build must stay below 57,344 B; the DIAG removal is the funding source for the new field.
- Hardware: requires the board on an external 5 V battery with the 1104 motor and gearbox attached; USB-only power cannot supply the 1.6–2.0 A stationary envelope.
