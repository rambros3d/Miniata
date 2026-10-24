## Context

Miniata integrates an STM32H503KBU6 MCU, a DRV8311H 3-phase gate driver (3-PWM hardware mode: MODE floating/Hi-Z, INL_x as separate GPIO bridge enables on PB1/PB0/PA7), an 1104 4300KV BLDC motor, a 21.15:1 reduction gearbox, and dual 14-bit MT6701 absolute magnetic encoders over a shared SPI2 SSI bus (`motEnc` on motor rotor SS1, `outEnc` on output horn SS2). 

While open-loop velocity drive has been verified over UART, it suffers from cogging stall and synchronous pull-in slip under gearbox friction when current is restricted to $\le 200\text{ mA}$ on USB power. SimpleFOC natively provides FOC commutation and motor-level velocity/angle control, but assumes a single sensor. This design establishes a dual-encoder cascaded architecture, a trapezoidal motion profile generator, a unified Control Table, and dual communication endpoints (UART for development, I2C/I3C for production).

## Goals / Non-Goals

**Goals:**
- **Cascaded Dual-Encoder Control**: Execute high-speed FOC commutation and velocity damping on `motEnc` (25 kHz TIM1), while an outer position loop tracks true joint angle on `outEnc` (500 Hz – 1 kHz).
- **Split Feedback Damping**: Compute position error on the output horn, but inject velocity damping from the motor rotor to prevent backlash chattering and limit cycles.
- **Continuous Multi-Turn Tracking**: Track full revolutions on `outEnc` across $[-\infty, +\infty]$ radians with true absolute reference on startup.
- **Trapezoidal Profile Generator**: Produce smooth, acceleration- and velocity-limited position setpoints without jerking gear teeth.
- **Unified Control Table**: Maintain a central memory map of all setpoints, telemetry, PID gains, limits, and system commands.
- **Dual-Mode Communication**:
  - `COMM_MODE=UART`: Human-readable ODrive-style ASCII parser + lean streaming telemetry (20–50 Hz).
  - `COMM_MODE=I2C`: Fast binary register read/write transactions and 16-byte burst telemetry read at address `0x30`.
- **Flash Configuration Persistence**: Store zero offset, PID gains, limits, electrical angle, and I2C address in Flash Sector 15 (`0x0801E000`).

**Non-Goals:**
- High-voltage (> 5V) motor drive: Strict current limit of $\le 200\text{ mA}$ ($V_q \le 0.35\text{ V}$) is maintained during USB testing.
- Fieldbus master implementation: Miniata acts strictly as a target/slave on I2C/I3C.

## Decisions

### 1. Cascaded Outer Position Loop vs. SimpleFOC Sensor Wrapper
- **Decision**: Implement an explicit outer position loop rather than wrapping both encoders inside a custom SimpleFOC `Sensor` subclass.
- **Rationale**: SimpleFOC's internal angle controller derives velocity from the linked sensor. If `outEnc` is linked directly to SimpleFOC, gearbox backlash induces severe velocity noise and phase lag, destabilizing FOC commutation. By linking `motEnc` to SimpleFOC in velocity mode, SimpleFOC provides rock-solid, high-frequency rotor damping, while our outer loop regulates the output horn.
- **Alternatives Considered**: Direct SimpleFOC angle control (rejected due to backlash-induced commutation loss).

### 2. Kinematics & Direction Inversion
- **Decision**: Map motor velocity to output velocity using $\omega_{\text{mot}} = -21.1538461 \times \omega_{\text{out}}$.
- **Rationale**: The gearbox has an inverted ratio ($\theta_{\text{out}} = -\frac{\theta_{\text{mot}}}{21.1538} + \text{offset}$).

### 3. Unified Control Table Architecture
- **Decision**: All setpoints, telemetry, configuration parameters, and system commands are mapped to numeric register addresses (`0x00`–`0x50`).
- **Rationale**: Decouples motion control logic from transport protocols. UART ASCII parser and I2C binary packet ISR write to the exact same struct fields, ensuring identical behavior across development and production.

### 4. Non-Volatile Storage in Flash Sector 15
- **Decision**: Reserve STM32H503 Sector 15 (`0x0801E000`–`0x0801FFFF`, 8 KB) for configuration storage.
- **Rationale**: The STM32H503KBU6 has 128 KB of flash. Bootloader occupies Sector 0 (`0x08000000`), Application occupies Sectors 1–7 (Bank 1). Storing configuration in Sector 15 (top of Bank 2) ensures it is never overwritten during application firmware updates.

## Risks / Trade-offs

- **[Risk 1: Startup Twitch during Electrical Alignment]** $\rightarrow$ SimpleFOC `initFOC()` applies DC voltage to align rotor zero. Mitigation: Once measured, save `zero_electric_angle` and `direction` to flash using `save`; subsequent boots load calibration instantly without twitching.
- **[Risk 2: Protocol Desync with Bootloader]** $\rightarrow$ Flashing an I2C application when UART Katapult is installed locks out communication. Mitigation: Enforce strict build flags (`-D COMM_MODE=UART` vs `-D COMM_MODE=I2C`) aligned with [`AGENTS.md`](file:///home/sun/Filelink/PCBs/Miniata/AGENTS.md).
- **[Risk 3: USB Overcurrent Brownout / Over-Clamped Voltage]** $\rightarrow$ USB rail must stay $\le 200\text{ mA}$ ($V_q \le 0.35\text{ V}$). Current `control_table.cpp` clamps `limit_voltage` to $1.0\text{ V}$ unconditionally, which is over-clamped for battery-mode testing ($\le 4.5\text{ V}$ permitted per `AGENTS.md`). The clamp logic needs correction.
