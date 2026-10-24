> **SUPERSEDED** by `openspec/changes/characterize-closed-loop-ceiling` (2026-10-24).
> This change was written against two assumptions later disproved: the motor has **7** pole
> pairs, not 6, and a 100+ rad/s output target is ~94% of the motor's 5 V no-load speed, so
> it is a stretch goal rather than a requirement. Its tasks 1.1–1.4 and 2.1 are additionally
> already satisfied by code that is on disk but was never checked off here. Kept for the
> bring-up history only — do not implement from this file.

## Why

Closed-loop position, velocity, and torque control on the Miniata dual-encoder actuator must be tested without current or voltage limits on external battery power. During bring-up, positive position feedback was identified due to an inverted gearbox sign in `motor_app.cpp`, and mechanical stiction required unconstrained voltage and friction-dithered electrical alignment to prevent detent locking. This change corrects the kinematic sign inversion, implements an automated multi-mode characterization test harness, and evaluates the motor's empirical maximum achievable velocity.

## What Changes

- **Kinematic Sign Inversion Fix**: Correct the motor-to-output velocity mapping in `motor_app.cpp` (`target_mot_vel = -MINIATA_GEAR_RATIO * v_cmd`) to match the inverted physical ratio ($\theta_{\text{out}} = -\theta_{\text{mot}} / 21.1538$).
- **Friction-Dithered Electrical Alignment**: Implement an alignment routine in firmware that vibrates/dithers phase voltage around the zero electrical detent to eliminate stiction-induced angle offset.
- **Unconstrained Battery Mode Limits**: Ensure voltage limits up to 4.5V–5.0V are cleanly accepted across all modes (torque, velocity, direct position, and trapezoidal profile) without tripping watchdog or resetting controllers.
- **Closed-Loop Multi-Mode Characterization Suite**: Develop and run an automated Python verification script that sequentially characterizes:
  1. Torque Mode (`t` setpoints from 0.5V to 4.0V)
  2. Velocity Mode (`v` setpoint ramp from 10 rad/s to 100+ rad/s) to identify the maximum velocity ceiling and commutation stability
  3. Position Modes (Direct `p` steps and Trapezoidal `q` smooth trajectory tracking).

## Capabilities

### New Capabilities
- `closed-loop-multi-mode-characterization`: Full closed-loop characterization suite spanning torque, velocity, and position modes with maximum velocity discovery.

### Modified Capabilities
<!-- None: existing core specs in openspec/specs/ are bootloader and open-loop bring-up specs -->

## Impact

- `firmware/src/motor_app.cpp`: Kinematic sign inversion fix and velocity setpoint routing.
- `firmware/src/comm_uart.cpp`: Dynamic voltage limit handling and calibration routines.
- `test-runner`: Python automated test runner in `scripts/` to measure velocity saturation and log telemetry.
