## ADDED Requirements

### Requirement: Cascaded Dual-Encoder Motion Control
The firmware SHALL execute high-speed SimpleFOC commutation and velocity damping using the motor rotor encoder (`motEnc` on SS1) at 25 kHz on TIM1, while simultaneously regulating the true output servo horn angle using the load encoder (`outEnc` on SS2) at an outer sample rate of $\ge 500\text{ Hz}$.

#### Scenario: Continuous position regulation under load
- **WHEN** a target output position is commanded
- **THEN** the outer loop computes position error on `outEnc` and sets the motor velocity target scaled by the 21.15:1 gear ratio, while SimpleFOC dampens rotor velocity to prevent gear chatter.

### Requirement: Trapezoidal Motion Profile Generation
The motion controller SHALL provide an acceleration- and velocity-limited trapezoidal trajectory generator for output horn position transitions.

#### Scenario: Smooth point-to-point transition
- **WHEN** command `q <pos> [vel_max] [acc_max]` is received
- **THEN** the trajectory generator produces reference position and velocity profiles that accelerate at $\le a_{\text{max}}$, coast at $\le v_{\text{max}}$, and decelerate smoothly to target position.

### Requirement: Unified Control Table
The firmware SHALL implement a centralized register map (Control Table) exposing all setpoints, telemetry readings, PID gains, limits, and system commands via byte offsets `0x00`–`0x50`.

#### Scenario: Register read and write
- **WHEN** a register is written via UART command or I2C transaction
- **THEN** the corresponding control parameter or setpoint updates immediately, and read operations return current measured state.

### Requirement: ODrive-Style UART Interface
In UART mode (`COMM_MODE=UART`), the firmware SHALL parse human-readable ASCII commands (`q`, `p`, `v`, `t`, `arm`, `disarm`, `zero`, `home`, `gain_pos`, `lim_pos`, `s`, `r`) on `PB6`/`PB7` at 250,000 baud and stream lean telemetry at 20–50 Hz without blocking execution.

#### Scenario: Asynchronous UART command execution
- **WHEN** command `q 1.57` is sent over serial while telemetry is actively streaming
- **THEN** the parser executes the motion command and confirms setpoint update without dropping telemetry frames.

### Requirement: Transactional I2C Target Interface
In I2C mode (`COMM_MODE=I2C`), the firmware SHALL respond as an I2C slave on address `0x30` (or configured address) on `PB6`/`PB7`, supporting single-register writes and burst telemetry reads.

#### Scenario: 16-byte burst telemetry read
- **WHEN** master issues a read starting at Register `0x20`
- **THEN** the target returns `PRESENT_OUT_POS`, `PRESENT_OUT_VEL`, `PRESENT_TORQUE_IQ`, and `PRESENT_MOT_POS` in a single uninterrupted I2C transaction.

### Requirement: Non-Volatile Configuration Persistence
The firmware SHALL support storing and retrieving zero position offset, PID tuning gains, safety limits, electrical calibration parameters, and bus address from STM32H503 Flash Sector 15 (`0x0801E000`).

#### Scenario: Config persistence across reboot
- **WHEN** command `save` (or write to Reg `0x50`) is executed and power is cycled
- **THEN** the servo loads saved gains, zero offset, and calibration on boot without requiring homing or recalibration.
