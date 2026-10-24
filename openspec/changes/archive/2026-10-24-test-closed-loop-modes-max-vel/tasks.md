## 1. Kinematic Mapping & Firmware Alignment Fixes

- [ ] 1.1 Invert the gearbox kinematic ratio in `firmware/src/motor_app.cpp` (`target_mot_vel = -MINIATA_GEAR_RATIO * v_cmd`) for `MODE_TRAP_POS`, `MODE_DIRECT_POS`, and `MODE_VELOCITY`.
- [ ] 1.2 Implement dither-assisted electrical angle calibration in `firmware/src/comm_uart.cpp` (`calib_dither`) to overcome gearbox stiction during alignment.
- [ ] 1.3 Ensure `lim_volt` dynamically syncs to `motor.voltage_limit`, `motor.PID_velocity.limit`, and `driver.voltage_limit` up to 4.5V without clamp regression.
- [ ] 1.4 Compile `miniata_uart` firmware and flash to MCU via Katapult UART at 250000 baud.

## 2. Multi-Mode Automated Verification Suite

- [ ] 2.1 Implement automated characterization script in `firmware/scripts/characterize_closed_loop.py` supporting graduated sweeps across Torque, Velocity, and Position modes.
- [ ] 2.2 Execute Stage 1: Closed-loop Torque Mode verification (`t 0.5` through `t 4.0`), measuring rotor response, output torque, and current scaling.
- [ ] 2.3 Execute Stage 2: Closed-loop Velocity Mode ramp and maximum velocity discovery (`v 10` up to saturation ceiling $\ge 80\text{--}100\text{ rad/s}$), recording output RPM, rotor RPM, and electrical frequency.
- [ ] 2.4 Execute Stage 3: Closed-loop Position Mode verification (Direct `p` steps and Trapezoidal `q` smooth trajectory tracking with zero steady-state error).
- [ ] 2.5 Generate performance summary report recording the empirical maximum velocity and control characteristics.
