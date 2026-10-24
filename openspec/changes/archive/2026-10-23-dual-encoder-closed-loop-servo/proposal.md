## Why

The Miniata actuator uses an 1104 BLDC motor coupled through a 21.15:1 reduction gearbox with two absolute MT6701 SSI encoders (rotor shaft `motEnc` and output servo horn `outEnc`). Open-loop velocity drive suffers from synchronous slip and cogging stall under gearbox friction, and SimpleFOC natively only supports single-sensor control. This change implements a dual-encoder closed-loop servo controller with cascaded split feedback (rotor-damped, load-tracked) and a unified Control Table communication architecture for UART (development) and I2C/I3C (production).

## What Changes

- **Cascaded Dual-Encoder Motion Controller**: Integrates SimpleFOC for high-speed (25 kHz TIM1) FOC commutation and velocity damping on `motEnc`, with an outer position controller tracking `outEnc` across continuous multi-turn angles ($-\infty$ to $+\infty$).
- **Trapezoidal Profile Generator**: Implements acceleration- and velocity-limited S-curve motion profiling on the output horn to prevent gear shock, backlash hunting, and current spikes.
- **Unified Control Table Architecture**: Establishes a centralized memory map (Control Table) storing setpoints, telemetry, PID gains, limits, and system commands.
- **ODrive-Style UART Interface**: Implements human-readable ASCII commands (`q <pos> [vel] [acc]`, `p <pos>`, `v <vel>`, `t <effort>`, `arm`, `disarm`, `zero`, `home`, `gain_pos`, `lim_pos`, `s`, `r`) with continuous 20–50 Hz telemetry streaming.
- **Transactional I2C/I3C Interface**: Implements register-based binary read/write transactions and 16-byte burst telemetry read on address `0x30` (reconfigurable via register `0x01` and persisted to flash).
- **Voltage Clamp & PID Tuning Fix**: Correct `control_table.cpp` over-clamped voltage limit (`1.0V` → `4.5V` for battery-mode operation per `AGENTS.md`) and tune `motor_app.cpp` velocity PID (`P` 0.08 → 0.15, `I` 1.0 → 5.0) to break gearbox stiction.
- **Non-Volatile Configuration Persistence**: Persists zero position offset, tuned PID gains, limits, electrical calibration parameters, and bus address into STM32H503 Flash Sector 15 (`0x0801E000`).

## Capabilities

### New Capabilities
- `closed-loop-servo-control`: Implements cascaded dual-encoder closed-loop position/velocity control, trapezoidal motion profiling, unified Control Table, and dual-mode communication (UART and I2C/I3C) on STM32H503.

### Modified Capabilities
None.

## Impact

- **Firmware**: Updates `firmware/src/motor_app.cpp`, introduces `firmware/src/control_table.h/.cpp`, `firmware/src/trapezoid.h/.cpp`, and `firmware/src/flash_config.h/.cpp`.
- **PlatformIO Configuration**: Adds build environments for `miniata_uart` and `miniata_i2c` in `firmware/platformio.ini`.
- **Hardware Resources**: Utilizes TIM1 for 6-PWM drive, SPI2 for dual MT6701 SSI encoders, ADC1 for internal telemetry, and Flash Sector 15 (`0x0801E000`) for config persistence.
