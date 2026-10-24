## 1. Unified Control Table & Data Models

- [x] 1.1 Implement `firmware/src/control_table.h` and `.cpp` with central register memory map, register read/write getters/setters, and default parameters.
- [x] 1.2 Implement multi-turn tracking and angle unwrapping for `outEnc` across $[-\infty, +\infty]$ radians.
- [x] 1.3 Implement continuous velocity and telemetry calculations (rotor velocity, output velocity, estimated torque current).

## 2. Motion Control & Trajectory Profiler

- [x] 2.1 Implement `firmware/src/trapezoid.h` and `.cpp` providing acceleration- and velocity-limited S-curve trajectory generation.
- [x] 2.2 Implement cascaded outer position controller evaluating position error on `outEnc` and outputting velocity setpoints scaled by -21.1538 gear ratio.
- [x] 2.3 Link `motEnc` to SimpleFOC `BLDCMotor` in velocity mode with 25 kHz TIM1 complementary 6-PWM drive and rotor velocity damping.
- [x] 2.4 Implement electrical angle alignment (`initFOC()`) with support for zero-twitch cached startup.

## 3. Communication Protocols (UART & I2C)

- [x] 3.1 Implement ODrive-style asynchronous ASCII parser in `firmware/src/comm_uart.cpp` for development mode on `PB6`/`PB7` (`q`, `p`, `v`, `t`, `arm`, `disarm`, `zero`, `home`, `gain_pos`, `lim_pos`, `s`, `r`).
- [x] 3.2 Implement non-blocking periodic telemetry streaming (20–50 Hz lean format + Arduino Serial Plotter mode).
- [x] 3.3 Implement transactional binary I2C slave driver in `firmware/src/comm_i2c.cpp` responding to address `0x30` with register read/write and 16-byte burst telemetry read.
- [x] 3.4 Add PlatformIO build environments for `miniata_uart` and `miniata_i2c` in `firmware/platformio.ini`.

## 4. Flash Configuration Persistence

- [x] 4.1 Implement `firmware/src/flash_config.h` and `.cpp` for STM32H503 Sector 15 (`0x0801E000`) erase, write, and read.
- [x] 4.2 Connect `save`, `load`, and `erase_config` commands to persist zero offset, PID gains, electrical calibration, and I2C address.

## 5. Voltage Clamp Fix & PID Tuning

- [x] 5.5 Correct `control_table.cpp` voltage clamp from `1.0V` to `4.5V` (battery-mode permitted per `AGENTS.md`); update `design.md` Risk 3.
- [x] 5.6 Tune `motor_app.cpp` velocity PID (`P` 0.08 → 0.15, `I` 1.0 → 5.0) for gearbox stiction breakaway.

## 6. Verification & Validation

- [x] 5.1 Build and flash `miniata_uart` firmware via Katapult over `/dev/ttyACM0`.
- [x] 5.2 Verify live closed-loop position response (`q 1.57`, `q -1.57`, `q 0.0`) under 5V USB power ($\le 200\text{ mA}$).
- [x] 5.3 Verify config persistence (`zero`, `save`, reboot, confirm zero position preserved).
- [x] 5.4 Verify in-app soft reset to Katapult bootloader via `'r'` and `0xF0`.
