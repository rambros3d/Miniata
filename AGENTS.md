# Agent Guidelines & Hardware Specifications for Miniata

This document records persistent hardware configurations, developer workflows, and safety rules for agents working on the Miniata codebase.

---

## 1. Bootloader & Firmware Flashing

- **Target MCU**: STM32H503KBU6 (UFQFPN32, 128 KB Flash, 32 KB RAM).
- **No Hardware Reset Button**: The board has no tactile reset switch.
- **Physical Connection Modes on PB6 / PB7**:
  - **Development Mode (UART)**: Host connects via 3.3V USB-to-UART adapter (`PB6` = USART1_TX to adapter RX, `PB7` = USART1_RX to adapter TX) at 250000 baud.
  - **Production Mode (I2C/I3C)**: Host connects via I2C/I3C master bus (e.g. CH341 USB adapter or robot host on `PB6` = SCL, `PB7` = SDA) at address `0x30`.
- **CRITICAL PROTOCOL SYNCHRONIZATION RULE**:
  - Whenever switching bootloader modes between UART and I2C/I3C, the application firmware in Sector 1 MUST be updated simultaneously to match the active protocol on `PB6`/`PB7`.
  - If the application on the chip still configures `PB6`/`PB7` as I2C when the bootloader is switched to UART (or vice versa), the 250 ms Katapult boot-window will elapse on reset, and the application will overwrite the pin alternate functions, rendering the UART/I2C communication port unresponsive from the host side until recovered via SWD.
  - **UART Pin Wiring (WCH-LinkE / USB-UART)**:
    - Host/Adapter **TX** $\rightarrow$ Miniata **`PB7`** (MCU `USART1_RX`)
    - Host/Adapter **RX** $\rightarrow$ Miniata **`PB6`** (MCU `USART1_TX`)
    - Host/Adapter **GND** $\rightarrow$ Miniata **`GND`**
  - **In-App UART Listener Requirement**:
    - In Development Mode, application firmware MUST initialize `HardwareSerial DevSerial(PB7, PB6)` at 250000 baud.
    - Application must continuously stream debug/telemetry and monitor incoming bytes for `0xF0`, `'r'`, or Katapult serial break to trigger `NVIC_SystemReset()` with the Katapult signature `0x5984E3FA6CA1589BULL` at `0x20007FF8`.
- **Katapult Bootloader**:
  - Resides in Sector 0 (`0x08000000`–`0x08001FFF`, 8 KB).
  - Application start address: `0x08002000` (Sector 1).
  - Katapult Magic Signature: `REQUEST_CANBOOT = 0x5984E3FA6CA1589BULL` located at the top of SRAM (`0x20007FF8`).
  - **UART Profile (Current Development Profile)**:
    - Binary: `test-firmware/bootloaders/katapult_uart.bin`
    - Hardware: `USART1` on `PB6` (TX) / `PB7` (RX) @ 250000 baud.
    - Flashtool command:
      ```bash
      python3 katapult/scripts/flashtool.py -d /dev/ttyUSB0 -b 250000 -f <firmware.bin>
      ```
  - **I2C / I3C Profile (Production Profile)**:
    - Binaries: `test-firmware/bootloaders/katapult_i2c.bin` / `katapult_i3c.bin`
    - Hardware: `I2C1` / `I3C1` on `PB6` (SCL) / `PB7` (SDA) @ address `0x30`.
    - Flashtool command:
      ```bash
      python3 katapult/scripts/flashtool.py --ch341 -a 0x30 -f <firmware.bin>
      ```
- **In-App Bootloader Soft-Reset Requirement**:
  - Firmware must provide an entry mechanism to request Katapult without requiring hardware power cycling:
    1. Disarm motor drivers (`digitalWrite(DRV_SLEEP, LOW)` and disable PWM).
    2. Disable interrupts (`__disable_irq()`).
    3. Write `*(volatile uint64_t*)0x20007FF8 = 0x5984E3FA6CA1589BULL`.
    4. Trigger soft-reset via `NVIC_SystemReset()`.
  - On reboot, Katapult detects the signature, cancels its jump timer, and stays in bootloader mode permanently for flashing.

---

## 2. DRV8311H 3-Phase Gate Driver & Motor Control

- **Driver Architecture**: DRV8311HRRWR in **3x PWM hardware mode** (`MODE` pin floating/Hi-Z).
- **Control Principle in 3x PWM Mode**:
  - `INH_x` controls output state: `1` = High, `0` = Low (when enabled).
  - `INL_x` acts as active-high bridge enable: `1` = Half-bridge active, `0` = Half-bridge Hi-Z.
  - Driver class: Use `BLDCDriver3PWM(INH_A, INH_B, INH_C, INL_A, INL_B, INL_C)`.
- **Enable / Sleep Control**:
  - `DRV_SLEEP` on **`PB15`** (`nSLEEP`).
  - Drive `HIGH` to wake up the charge pump and gate drives. Drive `LOW` for low-power sleep.
  - Also serves as dummy SPI2 MOSI during encoder bus init, then re-muxed to GPIO.
- **Timer & PWM Pin Mapping (3x PWM on TIM1 + GPIO Enables)**:
  - Phase A: PWM `INH_A` = **`PB5`** (`TIM1_CH3`, AF1) | Enable `INL_A` = **`PB1`** (GPIO Output)
  - Phase B: PWM `INH_B` = **`PA9`** (`TIM1_CH2`, AF1) | Enable `INL_B` = **`PB0`** (GPIO Output)
  - Phase C: PWM `INH_C` = **`PA8`** (`TIM1_CH1`, AF1) | Enable `INL_C` = **`PA7`** (GPIO Output)
- **Power & Current Safety**:
  - Connected motor: **1104 4300KV drone motor**, **12N14P = 7 pole pairs** (12 stator slots, 14 rotor magnets).
    - Measured on the bench: one electrical turn advances the rotor by $\Delta\theta_m \approx 0.8904$ rad, so $PP = 2\pi / 0.8904 = 7.06$. The `pp` command re-measures this; `pole_pairs` is persisted in Sector 15.
    - Earlier documentation said 6 pole pairs — that is wrong and must not be reintroduced. It matters twice: it scales the electrical frequency ($f_{elec} = \omega_{rotor} \cdot PP / 2\pi$) and it sets the commutation ceiling.
  - Internal winding resistance is very low ($\approx 0.50\,\Omega\text{--}0.60\,\Omega$ phase). Stationary current is simply $I = V/R$, so the voltage limit is a current limit in disguise. The DRV8311's overcurrent comparator trips cycle-by-cycle at $\approx 3.2\text{ A}$ — a stationary command above roughly 1.6 V sits on that rail, whines audibly, and delivers almost no torque.
  - **Stationary envelope depends on the power source**, and the two regimes must not be conflated:
    - **USB 5V (1 A port budget)**: coil current MUST stay under **$\le 1\text{ A}$** total, i.e. `voltage_limit` $\le 0.4\text{ V}$–$0.5\text{ V}$ stationary. Sustained motion above ~20 rad/s output is not feasible.
    - **External 5V battery**: `voltage_limit` $\le 0.8\text{ V}$–$1.0\text{ V}$ stationary ($\approx 1.6\text{ A}$–$2.0\text{ A}$, safely below OCP) for breakaway torque and stiction.
    - **Only while the rotor is turning** may the voltage rise toward the full 5.0 V rail, because back-EMF opposes it: $V_{ceiling} \approx 1.0 + |\omega_{rotor}| / 450$ (450 rad/s per volt = 4300 RPM/V), clamped at 5.0 V. That formula exhausts the rail at about 85 rad/s output; any velocity above that needs more than 5 V, not more current.
  - The closed-loop velocity ceiling is to be characterized in the **external-battery** regime (`openspec/changes/characterize-closed-loop-ceiling`). Results from a USB-powered run are not comparable — the port's 1 A budget saturates long before the motor does.

---

## 3. Directory Conventions

- `firmware-barefoc/`: Authoritative BareFOC Rust firmware project for Miniata (dual MT6701 SSI encoders, DRV8311 gate driver, I2C / UART control table).
- `firmware-simplefoc/`: Legacy SimpleFOC C++ firmware project (SimpleFOC motor control + dual MT6701 SSI encoders).
- `test-firmware/`: Authoritative hardware diagnostic tests and compiled bootloader binaries (`katapult_i2c.bin`, `katapult_i3c.bin`, `katapult_i3c_fallback.bin`, `katapult_uart.bin`).

---

## 4. Agent Interaction & Decision Making

- **MANDATORY**: Always use the `ask_question` tool to discuss requirements, architecture options, control designs, and trade-offs with the user. Never rely solely on open-ended free text when proposing architectural paths or seeking user alignment.
